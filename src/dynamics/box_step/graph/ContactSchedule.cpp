// Расписание касаний на кадр: раскраска графа, порядок обхода и пачки по восемь для широкого решателя.
// Касания одного цвета не делят подвижных тел, поэтому их решают в любом порядке и любым числом потоков.

#include "../solver/ContactConstraint.h"
#include "../threads/Parallel.h"
#include "Islands.h"

#include <algorithm>
#include <cstdint>

namespace kp::boxstep {
namespace {

// Цвета как у Box3D (B3_GRAPH_COLOR_COUNT, B3_DYNAMIC_COLOR_COUNT): касания двух подвижных тел берут младшие цвета,
// касания со статикой — старшие сверху вниз, а не нашедшие цвета уходят в переполнение.
constexpr int kGraphColorCount = 24;
constexpr int kOverflowColor = kGraphColorCount - 1;
constexpr int kDynamicColorCount = 20;
constexpr int kNoColor = -1;
constexpr int kBatchWidth = 8;

bool hasGraphColor(int color) { return color >= 0 && color < kOverflowColor; }

// Обход по ключу пары идёт по кругу стенок составного тела, и проход с одной итерацией копит перекос: вложенное
// ведро проваливалось в 5 случаях из 20. Box3D обходит по номерам касаний, порядок вразброс; здесь вразброс — по ключу.
std::uint64_t scatter(const PairFinder::Key& key)
{
    std::uint64_t hash = 0;
    for (int part : key) {
        hash = (hash ^ std::uint32_t(part)) * 0x9E3779B97F4A7C15ull;
        hash ^= hash >> 29;
    }
    return hash;
}

template<class KeyOf> void sortScattered(int* begin, int* end, KeyOf keyOf)
{
    std::sort(begin, end, [&](int x, int y) {
        const std::uint64_t hashX = scatter(keyOf(x)), hashY = scatter(keyOf(y));
        return hashX < hashY || (hashX == hashY && x < y);
    });
}

// Цвета, занятые каждым подвижным телом. У статической опоры записи скорости нет, и цвет ей не мешает.
class ColorOccupancy {
public:
    explicit ColorOccupancy(const StepArray<BodySolverData>& bodies) : m_bodies(bodies), m_used(bodies.size(), 0) {}

    unsigned taken(const ContactConstraint& contact) const { return usedBy(contact.a) | usedBy(contact.b); }

    void occupy(const ContactConstraint& contact, int color)
    {
        if (m_bodies[contact.a].dynamic) m_used[contact.a] |= 1u << color;
        if (m_bodies[contact.b].dynamic) m_used[contact.b] |= 1u << color;
    }

    // Первый свободный цвет; не нашлось — переполнение.
    int firstFree(const ContactConstraint& contact) const
    {
        const unsigned taken = this->taken(contact);
        const bool bothDynamic = m_bodies[contact.a].dynamic && m_bodies[contact.b].dynamic;
        if (bothDynamic) {
            for (int color = 0; color < kDynamicColorCount; ++color)
                if (!(taken & (1u << color))) return color;
        } else {
            for (int color = kOverflowColor - 1; color >= 1; --color)
                if (!(taken & (1u << color))) return color;
        }
        return kOverflowColor;
    }

private:
    unsigned usedBy(int body) const { return m_bodies[body].dynamic ? m_used[body] : 0u; }

    const StepArray<BodySolverData>& m_bodies;
    StepArray<unsigned> m_used;
};

// Касание сохраняет прошлый цвет, пока тот свободен; новые и потерявшие цвет красятся после всех, вразброс.
void color(const PairList& list, const StepArray<BodySolverData>& bodies, std::vector<ContactMemory>& memory)
{
    ColorOccupancy occupancy(bodies);
    StepArray<int> uncolored;
    for (size_t i = 0; i < list.contacts.size(); ++i) {
        const ContactConstraint& contact = list.contacts[i];
        int& color = memory[size_t(contact.memorySlot)].color;
        if (hasGraphColor(color) && (occupancy.taken(contact) & (1u << color))) color = kNoColor;
        if (color == kNoColor) uncolored.push_back(int(i));
        else occupancy.occupy(contact, color);
    }
    sortScattered(uncolored.data(), uncolored.data() + uncolored.size(),
                  [&](int i) { return memory[size_t(list.contacts[size_t(i)].memorySlot)].key; });
    for (int i : uncolored) {
        const ContactConstraint& contact = list.contacts[size_t(i)];
        int& color = memory[size_t(contact.memorySlot)].color;
        color = occupancy.firstFree(contact);
        occupancy.occupy(contact, color);
    }
}

// Порядок обхода: переполнение первым, как в исходном решателе, затем цвета 0–22. Внутри цвета — по ключу пары,
// в переполнении — вразброс.
void orderByColor(std::vector<int>& order, const std::vector<ContactMemory>& contacts)
{
    const auto bucket = [](int color) { return color == kOverflowColor ? 0 : color + 1; };
    std::array<size_t, kGraphColorCount> start{};
    for (const auto& contact : contacts) ++start[size_t(bucket(contact.color))];
    size_t offset = 0;
    for (auto& count : start) {
        const size_t end = offset + count;
        count = offset;
        offset = end;
    }
    order.resize(contacts.size());
    for (size_t i = 0; i < contacts.size(); ++i) order[start[size_t(bucket(contacts[i].color))]++] = int(i);
    const size_t overflowEnd = start[0];
    sortScattered(order.data(), order.data() + overflowEnd, [&](int i) { return contacts[size_t(i)].key; });
}

// Пачки — восьмёрки подряд из списка цвета, как широкие ограничения b3PrepareContacts_Convex у Box3D
// (solver.c, be8c73189, MIT): у последней пачки цвета пустые полосы, пачка цвета не смешивает.
void packByColor(std::vector<Batch>& batches, const int* order, size_t count, const std::vector<ContactMemory>& memory)
{
    const auto colorAt = [&](size_t i) { return memory[size_t(order[i])].color; };
    for (size_t i = 0; i < count;) {
        Batch& batch = batches.emplace_back();
        batch.color = colorAt(i);
        while (i < count && batch.count < kBatchWidth && colorAt(i) == batch.color) batch.contact[size_t(batch.count++)] = order[i++];
    }
}

// Сначала общие касания по цветам — их решают стадии цветов всеми потоками; затем группы островов, у каждой свои
// пачки и свои тела — группу решает одно задание целиком.
void packSchedule(ContactSchedule& schedule, const PairList& list, const StepArray<BodySolverData>& bodies,
                  const std::vector<ContactMemory>& memory, bool islands)
{
    schedule.batches.clear(), schedule.islands.clear(), schedule.islandBodies.clear();
    const auto packAllShared = [&] {
        packByColor(schedule.batches, schedule.scalarOrder.data(), schedule.scalarOrder.size(), memory);
        schedule.sharedBatches = schedule.batches.size();
    };
    if (!islands) return packAllShared();
    const IslandGroups groups(list, bodies);
    if (!groups.count()) return packAllShared();

    const size_t sharedBucket = groups.count();
    const Buckets contacts(schedule.scalarOrder, sharedBucket + 1, [&](int contact) {
        const int group = groups.ofContact(contact);
        return group == kShared ? int(sharedBucket) : group;
    });
    packByColor(schedule.batches, contacts.begin(sharedBucket), contacts.size(sharedBucket), memory);
    schedule.sharedBatches = schedule.batches.size();

    std::vector<int> everyBody(bodies.size());
    std::iota(everyBody.begin(), everyBody.end(), 0);
    Buckets members(everyBody, groups.count(), [&](int body) { return groups.ofBody(body); });
    for (size_t group = 0; group < groups.count(); ++group) {
        packByColor(schedule.batches, contacts.begin(group), contacts.size(group), memory);
        schedule.islands.push_back({members.end(group), schedule.batches.size()});
    }
    schedule.islandBodies = members.release();
}

// Стадии — отрезки одного цвета, которые решаются параллельно с зерном grain. Переполнение и серии короче minimum
// сливаются в последовательные отрезки (grain = 0).
template<class ColorOf>
void splitStages(std::vector<ColorStage>& stages, size_t count, size_t minimum, size_t grain, ColorOf colorOf)
{
    stages.clear();
    if (count < minimum) return;
    for (size_t begin = 0; begin < count;) {
        const int color = colorOf(begin);
        size_t end = begin + 1;
        while (end < count && colorOf(end) == color) ++end;
        const bool parallel = hasGraphColor(color) && end - begin >= minimum;
        const bool extendSerial = !parallel && !stages.empty() && !stages.back().grain;
        if (parallel) stages.push_back({end, grain});
        else if (extendSerial) stages.back().end = end;
        else stages.push_back({end, 0});
        begin = end;
    }
    if (stages.size() == 1 && !stages.front().grain) stages.clear();
}

// Пачка из четырёх и больше касаний одного цвета идёт широким решателем; переполнение может делить тело,
// поэтому оно, как у Box3D, решается поштучно.
void assignSolvers(ContactSchedule& schedule)
{
    schedule.packets = schedule.scalars = 0;
    for (Batch& batch : schedule.batches) {
        if (batch.count >= 4 && batch.color != kOverflowColor) {
            batch.packet = int(schedule.packets++);
        } else {
            batch.scalar = int(schedule.scalars);
            schedule.scalars += size_t(batch.count);
        }
    }
}

} // namespace

void updateSchedule(ContactSchedule& schedule, const PairList& list, const StepArray<BodySolverData>& bodies,
                    std::vector<ContactMemory>& memory, bool islands)
{
    schedule.reused = schedule.initialized && list.sameTopology && schedule.islandMode == islands;
    if (schedule.reused) return;

    color(list, bodies, memory);
    orderByColor(schedule.scalarOrder, memory);
    packSchedule(schedule, list, bodies, memory, islands);
    assignSolvers(schedule);
    schedule.islandMode = islands;

    splitStages(schedule.scalarStages, schedule.scalarOrder.size(), kParallelContacts, 16,
                [&](size_t i) { return memory[size_t(schedule.scalarOrder[i])].color; });
    splitStages(schedule.packetStages, schedule.sharedBatches, kColorPackets, 8,
                [&](size_t i) { return schedule.batches[i].color; });
    schedule.initialized = true;
}

} // namespace kp::boxstep
