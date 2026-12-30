// Составляет расписание касаний на кадр: какие восемь касаний
// решаются одной командой и какой поток их возьмёт.
//
// Тела поделены на области — соседние места в куче. Касания внутри области решает один поток
// подряд, никого не ожидая. Касания между областями решаются следом: четыре соседние области
// сливаются в одну, и так до единственной. Раскраски графа, как у Box3D, здесь нет: каждый
// цвет заставляет ждать всех, а область ждёт только конца своего уровня.

#include "ContactSchedule.hpp"

#include "ContactList.hpp"
#include "threads/FrameScheduler.hpp"
#include "collision/ContactSearch.hpp"

#include <algorithm>

namespace kp {
namespace {

constexpr int kMergeBits = 2;  // уровнем выше сливаются 2² = 4 соседние области
constexpr size_t kLanes = 8;   // касаний в полной пачке
constexpr size_t kWindow = 64; // пачек, среди которых ищется место касанию: столько битов в слове
constexpr int kLeastWide = 4;  // пачка короче решается поштучно

// Касания, разложенные по областям всех уровней. У областей одного уровня нет общих подвижных тел.
struct RegionBins {
    StepArray<int> contacts;
    StepArray<size_t> end;         // конец каждой области в contacts
    StepArray<size_t> firstRegion; // первая область каждого уровня и конец последней

    size_t begin(size_t region) const { return region ? end[region - 1] : 0; }
};

// Области уровня 0 — листья дерева; выше их вчетверо меньше, пока не останется одна.
StepArray<size_t> layOutLevels(size_t regions) {
    StepArray<size_t> first;
    first.push_back(0);
    for (size_t count = regions;; count = ((count - 1) >> kMergeBits) + 1) {
        first.push_back(first.back() + count);
        if (count <= 1) return first;
    }
}

RegionBins sortByRegion(const EdgeArray& edges, const ContactSearch& geometry) {
    RegionBins bins;
    bins.firstRegion = layOutLevels(geometry.regions());

    // Касание попадает в самую мелкую область, где лежат оба его тела.
    const auto regionOf = [&](const ContactEdge& edge) {
        int a = geometry.region(edge.isActiveA ? edge.a : edge.b);
        int b = edge.isActiveB ? geometry.region(edge.b) : a;
        size_t level = 0;
        for (; a != b; ++level) {
            a >>= kMergeBits;
            b >>= kMergeBits;
        }
        return bins.firstRegion[level] + size_t(a);
    };

    // В мире без единой формы областей нет, а с ними и касаний.
    if (bins.firstRegion.back() == 0) return bins;

    // Сортировка подсчётом: порядок касаний внутри области прежний.
    StepArray<int> region(edges.size(), -1);
    bins.end.assign(bins.firstRegion.back(), 0);
    for (size_t c = 0; c < edges.size(); ++c) {
        if (!edges[c].solvedByPasses || !edges[c].isActive()) continue;
        region[c] = int(regionOf(edges[c]));
        ++bins.end[region[c]];
    }
    for (size_t r = 1; r < bins.end.size(); ++r) bins.end[r] += bins.end[r - 1];
    bins.contacts.resize(bins.end.back());
    for (size_t c = edges.size(); c-- > 0;)
        if (region[c] >= 0) bins.contacts[--bins.end[region[c]]] = int(c);
    for (size_t r = 0; r + 1 < bins.end.size(); ++r) bins.end[r] = bins.end[r + 1];
    bins.end.back() = bins.contacts.size();
    return bins;
}

// Раскладывает касания одной области по пачкам: у восьми касаний пачки нет общих подвижных тел.
class BatchPacker {
public:
    // batchesOf — по телам: в каких пачках окна тело уже занято. После раскладки там снова нули.
    BatchPacker(const EdgeArray& edges, std::uint64_t* batchesOf, StepArray<ContactBatch>& batches)
        : m_edges(edges), m_batchesOf(batchesOf), m_batches(batches) {}

    // Касания, которые давили, идут отдельно от остальных: пачка
    // целиком без импульса пропускает тёплый старт и расслабление.
    void pack(const int* begin, const int* end) {
        StepArray<int> pressed, free;
        for (const int* contact = begin; contact < end; ++contact) {
            StepArray<int>& kind = m_edges[*contact].hadImpulse ? pressed : free;
            kind.push_back(*contact);
        }
        fill(pressed);
        fill(free);
    }

private:
    // Касание садится в первую пачку окна, где нет его тел, начиная со случайной. Такой
    // нет — заводится новая, а если окно полно, касание ждёт следующего окна.
    void fill(StepArray<int>& contacts) {
        StepArray<int> later;
        while (!contacts.empty()) {
            const size_t first = m_batches.size();
            size_t count = std::min(kWindow, (contacts.size() + kLanes - 1) / kLanes);
            m_batches.resize(first + count);
            std::uint64_t open = ~std::uint64_t(0) >> (kWindow - count);

            for (const int contact : contacts) {
                const ContactEdge& edge = m_edges[contact];
                std::uint64_t spare = open & ~busy(edge);
                if (!spare && count == kWindow) {
                    later.push_back(contact);
                    continue;
                }
                if (!spare) {
                    m_batches.emplace_back();
                    spare = std::uint64_t(1) << count++;
                    open |= spare;
                }

                const int place = nextBit(spare, int(edge.keyHash % count));
                ContactBatch& batch = m_batches[first + place];
                batch.contact[batch.contactCount++] = contact;
                if (batch.contactCount == int(kLanes)) open &= ~(std::uint64_t(1) << place);
                occupy(edge, std::uint64_t(1) << place);
            }

            for (const int contact : contacts) release(m_edges[contact]);
            contacts.swap(later);
            later.clear();
        }
    }

    // Первый единичный бит от места from по кругу.
    static int nextBit(std::uint64_t bits, int from) {
        const std::uint64_t above = bits & (~std::uint64_t(0) << from);
        return __builtin_ctzll(above ? above : bits);
    }

    std::uint64_t busy(const ContactEdge& edge) const {
        return (edge.isActiveA ? m_batchesOf[edge.a] : 0) | (edge.isActiveB ? m_batchesOf[edge.b] : 0);
    }

    void occupy(const ContactEdge& edge, std::uint64_t bit) {
        if (edge.isActiveA) m_batchesOf[edge.a] |= bit;
        if (edge.isActiveB) m_batchesOf[edge.b] |= bit;
    }

    void release(const ContactEdge& edge) {
        if (edge.isActiveA) m_batchesOf[edge.a] = 0;
        if (edge.isActiveB) m_batchesOf[edge.b] = 0;
    }

    const EdgeArray& m_edges;
    std::uint64_t* m_batchesOf;
    StepArray<ContactBatch>& m_batches;
};

// Полупустая пачка дороже своих касаний поодиночке.
void assignSolvers(ContactSchedule& schedule) {
    schedule.packets = 0;
    schedule.scalars = 0;
    schedule.wideContacts = 0;
    for (ContactBatch& batch : schedule.batches) {
        if (batch.contactCount >= kLeastWide) {
            batch.packetIndex = int(schedule.packets++);
            schedule.wideContacts += size_t(batch.contactCount);
        } else {
            batch.firstScalar = int(schedule.scalars);
            schedule.scalars += size_t(batch.contactCount);
        }
    }
}

// Пачки каждой области: области раскладываются врозь, каждая — своим заданием.
StepArray<StepArray<ContactBatch>> packRegions(const ContactList& list, const RegionBins& bins) {
    const size_t levels = bins.firstRegion.size() - 1;
    const size_t bodies = list.bodyData.size();
    StepArray<StepArray<ContactBatch>> packed(bins.end.size());
    StepArray<std::uint64_t> batchesOf(bodies * levels, 0); // у каждого уровня своя строка: потоки не делят тел
    const auto packRegion = [&](size_t region) {
        size_t level = 0;
        while (region >= bins.firstRegion[level + 1]) ++level;
        BatchPacker packer(list.edges, &batchesOf[bodies * level], packed[region]);
        packer.pack(bins.contacts.data() + bins.begin(region), bins.contacts.data() + bins.end[region]);
    };

    if (bins.contacts.size() >= kParallelContacts) {
        StageRunner{list.scheduler}.runJobs(FrameStage::Batches, packed.size(), packRegion);
    } else {
        for (size_t region = 0; region < packed.size(); ++region) packRegion(region);
    }
    return packed;
}

// Пачки областей — в одну ленту: уровень за уровнем, пустые области и уровни пропущены.
void joinRegions(ContactSchedule& schedule, const StepArray<StepArray<ContactBatch>>& packed,
                 const StepArray<size_t>& firstRegion) {
    schedule.batches.clear();
    schedule.regionEnds.clear();
    schedule.levelEnds.clear();
    for (size_t level = 0; level + 1 < firstRegion.size(); ++level) {
        for (size_t region = firstRegion[level]; region < firstRegion[level + 1]; ++region) {
            if (packed[region].empty()) continue;
            schedule.batches.insert(schedule.batches.end(), packed[region].begin(), packed[region].end());
            schedule.regionEnds.push_back(schedule.batches.size());
        }
        const size_t before = schedule.levelEnds.empty() ? 0 : schedule.levelEnds.back();
        if (schedule.regionEnds.size() > before) schedule.levelEnds.push_back(schedule.regionEnds.size());
    }
}

} // namespace

void updateSchedule(ContactSchedule& schedule, ContactList& list, const ContactSearch& geometry,
                    const ContactPlan& plan) {
    bool same = schedule.initialized && list.sameTopology;
    for (size_t c = 0; c < list.edges.size(); ++c) {
        ContactEdge& edge = list.edges[c];
        if (!edge.isActive()) continue; // остров спит: кто решал касание, понадобится, когда он проснётся
        const bool passed = plan.isSolvedByPasses(c);
        same &= passed == edge.solvedByPasses;
        edge.solvedByPasses = passed;
    }
    schedule.reused = same;
    if (same) return;

    const RegionBins bins = sortByRegion(list.edges, geometry);
    joinRegions(schedule, packRegions(list, bins), bins.firstRegion);
    assignSolvers(schedule);
    schedule.initialized = true;
}

} // namespace kp
