// Расписание касаний на кадр: чья область и какая в ней пачка. Раскраски графа, как у Box3D, нет: цвет — одно ожидание всех потоков на
// каждом проходе, а область ждёт только конца уровня.

#include "../solver/ContactConstraint.h"
#include "../threads/ColorPass.h"

#include <algorithm>

namespace kp::boxstep {
namespace {

constexpr int kSpan = 2;              // бит номера: области уровня выше — по четыре соседних
constexpr size_t kLanes = 8, kWindow = 64; // касаний в пачке; пачек, среди которых ищется место
constexpr int kLeastWide = 4;         // касаний: короче — поштучно

// Касания, разложенные по областям всех уровней; у областей одного уровня общих подвижных тел нет.
struct Bins {
    StepArray<int> items;
    StepArray<size_t> end;    // конец области в items
    StepArray<size_t> level;  // первая область каждого уровня и конец
    size_t begin(size_t bin) const { return bin ? end[bin - 1] : 0; }
};

Bins sortByRegion(const EdgeArray& edges, const ShapePairSearch& geometry)
{
    Bins bins;
    bins.level.push_back(0);
    for (size_t count = geometry.regions();; count = ((count - 1) >> kSpan) + 1) {
        bins.level.push_back(bins.level.back() + count);
        if (count <= 1) break;
    }
    const auto binOf = [&](const ContactEdge& edge) {
        int a = geometry.region(edge.dynamicA ? edge.a : edge.b), b = edge.dynamicB ? geometry.region(edge.b) : a;
        size_t level = 0;
        for (; a != b; ++level) a >>= kSpan, b >>= kSpan;
        return bins.level[level] + size_t(a);
    };
    StepArray<int> binned(edges.size(), -1);
    bins.end.assign(bins.level.back(), 0);
    for (size_t c = 0; c < edges.size(); ++c)
        if (edges[c].passed && edges[c].solved()) ++bins.end[size_t(binned[c] = int(binOf(edges[c])))];
    for (size_t bin = 1; bin < bins.end.size(); ++bin) bins.end[bin] += bins.end[bin - 1];
    bins.items.resize(bins.end.back());
    for (size_t c = edges.size(); c-- > 0;)
        if (binned[c] >= 0) bins.items[--bins.end[size_t(binned[c])]] = int(c);
    for (size_t bin = 0; bin + 1 < bins.end.size(); ++bin) bins.end[bin] = bins.end[bin + 1];
    bins.end.back() = bins.items.size();
    return bins;
}

// Пачки одной области. used — по телам: в каких пачках окна тело уже есть; после раскладки — снова нули.
class Packer {
public:
    Packer(const EdgeArray& edges, std::uint64_t* used, StepArray<Batch>& batches) : m_edges(edges), m_used(used), m_batches(batches) {}

    // Касания с импульсом, затем без него: пачка целиком без импульса пропускает тёплый старт и расслабление (Packet::idle).
    void pack(const int* begin, const int* end)
    {
        StepArray<int> pressed, free;
        for (const int* c = begin; c < end; ++c) (m_edges[size_t(*c)].pressed ? pressed : free).push_back(*c);
        fill(pressed), fill(free);
    }

private:
    // Место касания — первая пачка окна без его тел, считая от случайной; нет такой — новая, а окно полно — следующее окно.
    void fill(StepArray<int>& contacts)
    {
        StepArray<int> later;
        while (!contacts.empty()) {
            const size_t first = m_batches.size();
            size_t packs = std::min(kWindow, (contacts.size() + kLanes - 1) / kLanes);
            m_batches.resize(first + packs);
            std::uint64_t open = ~std::uint64_t(0) >> (kWindow - packs);
            for (const int c : contacts) {
                const ContactEdge& edge = m_edges[size_t(c)];
                std::uint64_t spare = open & ~busy(edge);
                if (!spare && packs == kWindow) {
                    later.push_back(c);
                    continue;
                }
                if (!spare) m_batches.emplace_back(), spare = std::uint64_t(1) << packs++, open |= spare;
                const int place = nextBit(spare, int(edge.scatter % packs));
                Batch& batch = m_batches[first + size_t(place)];
                batch.contact[size_t(batch.count++)] = c;
                if (batch.count == int(kLanes)) open &= ~(std::uint64_t(1) << place);
                occupy(edge, std::uint64_t(1) << place);
            }
            for (const int c : contacts) release(m_edges[size_t(c)]);
            contacts.swap(later), later.clear();
        }
    }

    static int nextBit(std::uint64_t bits, int from)
    {
        const std::uint64_t above = bits & (~std::uint64_t(0) << from);
        return __builtin_ctzll(above ? above : bits);
    }
    std::uint64_t busy(const ContactEdge& e) const { return (e.dynamicA ? m_used[e.a] : 0) | (e.dynamicB ? m_used[e.b] : 0); }
    void occupy(const ContactEdge& e, std::uint64_t bit)
    {
        if (e.dynamicA) m_used[e.a] |= bit;
        if (e.dynamicB) m_used[e.b] |= bit;
    }
    void release(const ContactEdge& e)
    {
        if (e.dynamicA) m_used[e.a] = 0;
        if (e.dynamicB) m_used[e.b] = 0;
    }

    const EdgeArray& m_edges;
    std::uint64_t* m_used;
    StepArray<Batch>& m_batches;
};

// Пачка из kLeastWide касаний и больше — широкому решателю, короче — поштучно.
void assignSolvers(ContactSchedule& schedule)
{
    schedule.packets = schedule.scalars = schedule.wideContacts = 0;
    for (Batch& batch : schedule.batches)
        if (batch.count >= kLeastWide) batch.packet = int(schedule.packets++), schedule.wideContacts += size_t(batch.count);
        else batch.scalar = int(schedule.scalars), schedule.scalars += size_t(batch.count);
}

void pack(ContactSchedule& schedule, PairList& list, const Bins& bins)
{
    const size_t levels = bins.level.size() - 1, bodies = list.data.size();
    StepArray<StepArray<Batch>> packed(bins.end.size());
    StepArray<std::uint64_t> used(bodies * levels, 0);
    const auto job = [&](size_t bin) {
        size_t level = 0;
        while (bin >= bins.level[level + 1]) ++level;
        Packer(list.edges, &used[bodies * level], packed[bin]).pack(bins.items.data() + bins.begin(bin), bins.items.data() + bins.end[bin]);
    };
    if (bins.items.size() >= kParallelContacts) ColorPass{list.task}.jobs(FrameStage::batches, packed.size(), job);
    else for (size_t bin = 0; bin < packed.size(); ++bin) job(bin);
    schedule.batches.clear(), schedule.regions.clear(), schedule.levels.clear();
    for (size_t level = 0; level < levels; ++level) {
        for (size_t bin = bins.level[level]; bin < bins.level[level + 1]; ++bin) {
            if (packed[bin].empty()) continue;
            schedule.batches.insert(schedule.batches.end(), packed[bin].begin(), packed[bin].end());
            schedule.regions.push_back(schedule.batches.size());
        }
        if (schedule.regions.size() > (schedule.levels.empty() ? 0 : schedule.levels.back())) schedule.levels.push_back(schedule.regions.size());
    }
}

} // namespace

void updateSchedule(ContactSchedule& schedule, PairList& list, const ShapePairSearch& geometry, const ContactPlan& plan)
{
    bool same = schedule.initialized && list.sameTopology;
    for (size_t c = 0; c < list.edges.size(); ++c) {
        ContactEdge& edge = list.edges[c];
        if (!edge.solved()) continue; // спит или стоит: кто его решал, вспомнится, когда проснётся
        const bool passed = plan.passes(c);
        same &= passed == edge.passed, edge.passed = passed;
    }
    schedule.reused = same;
    if (same) return;
    Bins bins = sortByRegion(list.edges, geometry);
    pack(schedule, list, bins);
    assignSolvers(schedule);
    schedule.initialized = true;
}

} // namespace kp::boxstep
