// Решатель касаний пачками по восемь, как contact_solver_wide.inl у Box3D: восемь площадок без общих тел — одна пачка
// (Packet), у каждого числа площадки своя полоса AVX2. Тела собираются в полосы и возвращаются обратно
// транспонированием 8 × 8 (b3GatherBodies, b3ScatterBodies); формулы — ContactKernel.h, общие с поштучным решателем.

#include "ContactKernel.h"
#include "ContactMasses.h"
#include "EnergyGuard.h"
#include "../body/PoseIntegration.h"
#include "../threads/ColorPass.h"

#include <algorithm>
#include <cstring>

namespace kp::boxstep {
namespace {

using Tile = std::array<FloatLane8, 8>;  // восемь строк по восемь чисел
using LaneBodies = std::array<int, 8>;   // номер тела в каждой полосе

KP_CONTACT_INLINE Tile transpose(const Tile& rows)
{
    Tile pairs, quads, result;
    for (int i = 0; i < 8; i += 2) {
        pairs[i] = _mm256_unpacklo_ps(rows[i], rows[i + 1]);
        pairs[i + 1] = _mm256_unpackhi_ps(rows[i], rows[i + 1]);
    }
    for (int j = 0; j < 8; j += 4) {
        quads[j] = _mm256_shuffle_ps(pairs[j], pairs[j + 2], 0x44);
        quads[j + 1] = _mm256_shuffle_ps(pairs[j], pairs[j + 2], 0xee);
        quads[j + 2] = _mm256_shuffle_ps(pairs[j + 1], pairs[j + 3], 0x44);
        quads[j + 3] = _mm256_shuffle_ps(pairs[j + 1], pairs[j + 3], 0xee);
    }
    for (int k = 0; k < 4; ++k) {
        result[k] = _mm256_permute2f128_ps(quads[k], quads[k + 4], 0x20);
        result[k + 4] = _mm256_permute2f128_ps(quads[k], quads[k + 4], 0x31);
    }
    return result;
}

static_assert(offsetof(BodyState, v) == 0 && offsetof(BodyState, w) == 16);
// Скорости и поза записывают нули в те же поля, что и конструктор состояния.
static_assert(offsetof(BodyState, padV) == 12 && offsetof(BodyState, padW) == 28 && offsetof(BodyState, padP) == 44);
static_assert(BodyState{}.padV == 0 && BodyState{}.padW == 0 && BodyState{}.padP == 0);
static_assert(sizeof(BodyState) == 16 * sizeof(float) && offsetof(BodyState, deltaPosition) == 32 && offsetof(BodyState, deltaRotation) == 48);
static_assert(std::is_trivially_copyable_v<BodyState> && alignof(BodyState) >= alignof(FloatLane8));

// У тела два блока по 32 байта: скорости и приращения позы. Постоянные номера
// полос позволяют передать блоки в транспонирование без копии массива на стеке.
template<size_t offset>
KP_CONTACT_INLINE Tile gatherBlock(const StepArray<BodyState>& states, const LaneBodies& ids)
{
    static_assert(offset + sizeof(FloatLane8) <= sizeof(BodyState));
    const auto load = [&](int lane) {
        FloatLane8 block;
        const auto* bytes = reinterpret_cast<const unsigned char*>(&states[ids[lane]]);
        std::memcpy(&block, bytes + offset, sizeof(block));
        return block;
    };
    return transpose({load(0), load(1), load(2), load(3), load(4), load(5), load(6), load(7)});
}

template<bool withPose>
KP_CONTACT_INLINE State<FloatLane8> gatherBodies(const StepArray<BodyState>& states, const LaneBodies& ids)
{
    const Tile velocity = gatherBlock<0>(states, ids);
    State<FloatLane8> lanes{};
    lanes.v = {velocity[0], velocity[1], velocity[2]}, lanes.w = {velocity[4], velocity[5], velocity[6]};
    if constexpr (withPose) {
        const Tile pose = gatherBlock<offsetof(BodyState, deltaPosition)>(states, ids);
        lanes.deltaPosition = {pose[0], pose[1], pose[2]}, lanes.deltaRotation = {{pose[4], pose[5], pose[6]}, pose[7]};
    }
    return lanes;
}

// Скорости обратно — только телам, отмеченным в writeMask: статика и повторные полосы не пишутся.
KP_CONTACT_INLINE void scatterBodies(StepArray<BodyState>& states, const LaneBodies& ids, const State<FloatLane8>& lanes, unsigned writeMask)
{
    if (writeMask == 0) return;
    const Tile rows = transpose({lanes.v.x, lanes.v.y, lanes.v.z, FloatLane8{}, lanes.w.x, lanes.w.y, lanes.w.z, FloatLane8{}});
    const auto store = [&](int lane) {
        std::memcpy(static_cast<void*>(&states[ids[lane]]), &rows[lane], sizeof(FloatLane8));
    };
    if (writeMask == 255) {
        store(0); store(1); store(2); store(3);
        store(4); store(5); store(6); store(7);
        return;
    }
    for (int lane = 0; lane < 8; ++lane)
        if (writeMask & (1u << lane)) store(lane);
}

KP_CONTACT_INLINE void scatterPoses(StepArray<BodyState>& states, const LaneBodies& ids, const State<FloatLane8>& lanes, unsigned writeMask)
{
    const Tile rows = transpose({lanes.deltaPosition.x, lanes.deltaPosition.y, lanes.deltaPosition.z, FloatLane8{},
                                 lanes.deltaRotation.v.x, lanes.deltaRotation.v.y, lanes.deltaRotation.v.z, lanes.deltaRotation.w});
    for (int lane = 0; lane < 8; ++lane)
        if (writeMask & (1u << lane)) std::memcpy(reinterpret_cast<unsigned char*>(&states[ids[lane]]) + offsetof(BodyState, deltaPosition), &rows[lane], sizeof(FloatLane8));
}

// Восемь соседних тел двигаются независимо, в порядке номеров.
void advanceEightPoses(StepArray<BodyState>& states, int first, float h, float maxSpin)
{
    const LaneBodies ids{first, first + 1, first + 2, first + 3, first + 4, first + 5, first + 6, first + 7};
    auto lanes = gatherBodies<true>(states, ids);
    if (advancePose(lanes, h, maxSpin)) scatterBodies(states, ids, lanes, 255);
    scatterPoses(states, ids, lanes, 255);
}

// Обратная инерция и масса тел полос; ответ — маска полос с телом, у которого есть масса.
unsigned packBodies(Symmetric<FloatLane8>& inverseInertia, FloatLane8& invMass, const LaneBodies& ids, const BodySolverData* data)
{
    static_assert(offsetof(BodySolverData, inverseInertia) == 0 && offsetof(BodySolverData, invMass) == 6 * sizeof(float));
    Tile rows;
    for (int k = 0; k < 8; ++k) std::memcpy(&rows[k], &data[ids[k]], sizeof(FloatLane8));
    const Tile columns = transpose(rows);
    inverseInertia = {columns[0], columns[1], columns[2], columns[3], columns[4], columns[5]};
    invMass = columns[6];
    return unsigned(_mm256_movemask_ps(_mm256_cmp_ps(invMass, _mm256_setzero_ps(), _CMP_GT_OQ)));
}

// Восемь касаний: по 32 байта записи с места offset — в восемь столбцов.
template<size_t offset>
KP_CONTACT_INLINE Tile columnsOf(const std::array<const Contact*, 8>& contacts)
{
    static_assert(offset % sizeof(FloatLane8) == 0 && offset + sizeof(FloatLane8) <= sizeof(Contact));
    Tile rows;
    for (int k = 0; k < 8; ++k) std::memcpy(&rows[k], reinterpret_cast<const unsigned char*>(contacts[k]) + offset, sizeof(FloatLane8));
    return transpose(rows);
}
static_assert(offsetof(Contact, friction) == 44 && offsetof(Contact, restitution) == 48 && sizeof(PointInput<float>) == sizeof(FloatLane8));
static_assert(offsetof(StoredLoad, tangent) == 16 && offsetof(StoredLoad, twist) == 28 && sizeof(StoredLoad) == sizeof(FloatLane8));

template<int index>
KP_CONTACT_INLINE void packPoint(Point<FloatLane8>& out, const std::array<const Contact*, 8>& contacts)
{
    const Tile columns = columnsOf<offsetof(Contact, points) + index * sizeof(PointInput<float>)>(contacts);
    out.a = {columns[0], columns[1], columns[2]}, out.b = {columns[3], columns[4], columns[5]};
    out.separation = columns[6], out.approach = columns[7];
}

// Пачка из восьми площадок: ни одно подвижное тело не встречается в ней дважды.
struct Packet {
    Patch<FloatLane8> patch;
    Load<FloatLane8> load;
    LaneBodies a{}, b{}, contactIds{};
    unsigned writeMaskA{}, writeMaskB{};
    int pointCount{}, liveLanes{};
    bool idle{}; // ни у одной площадки нет импульса: тёплый старт пуст, а расслаблять нечего

    void prepare(const Batch& batch, const PairList& list, const Step& step)
    {
        liveLanes = batch.count;
        contactIds = batch.contact;
        // Заполняем остаток допустимым входом. Из повторных полос ничего не записываем.
        std::fill(contactIds.begin() + liveLanes, contactIds.end(), contactIds[liveLanes - 1]);
        std::array<const Contact*, 8> contacts;
        FloatLane8 counts;
        for (int k = 0; k < 8; ++k) {
            const Contact& contact = list.contacts[size_t(contactIds[k])];
            contacts[k] = &contact, a[k] = contact.a(), b[k] = contact.b();
            pointCount = std::max(pointCount, int(contact.count)), counts[k] = float(contact.count);
        }
        const unsigned live = (1u << liveLanes) - 1;
        writeMaskA = live & packBodies(patch.inverseInertiaA, patch.invMassA, a, list.data.data());
        writeMaskB = live & packBodies(patch.inverseInertiaB, patch.invMassB, b, list.data.data());
        takeMaterial(contacts);
        packPoint<0>(patch.points[0], contacts), packPoint<1>(patch.points[1], contacts);
        if (pointCount > 2) packPoint<2>(patch.points[2], contacts), packPoint<3>(patch.points[3], contacts);
        prepareMasses(patch, counts, pointCount);
        if (step.rolling > 0) prepareRolling(patch);
        takeLoad(contacts, step.rolling > 0);
        idle = empty();
    }

    void takeMaterial(const std::array<const Contact*, 8>& contacts)
    {
        const Tile surface = columnsOf<offsetof(Contact, normal)>(contacts);
        patch.normal = {surface[0], surface[1], surface[2]}, patch.friction = surface[3], patch.restitution = surface[4];
        patch.t1 = tangentOf(patch.normal), patch.t2 = patch.t1.cross(patch.normal);
    }

    // Касательный импульс хранится вектором в мире: новые касательные площадки берут его проекции.
    void takeLoad(const std::array<const Contact*, 8>& contacts, bool rolling)
    {
        const Tile stored = columnsOf<offsetof(Contact, load)>(contacts);
        const Vec<FloatLane8> tangent{stored[4], stored[5], stored[6]};
        for (int i = 0; i < 4; ++i) load.normal[size_t(i)] = stored[size_t(i)];
        load.tangent1 = patch.t1.dot(tangent), load.tangent2 = patch.t2.dot(tangent), load.twist = stored[7];
        if (!rolling) return;
        const Tile last = columnsOf<offsetof(Contact, rolling)>(contacts);
        load.rolling = {last[0], last[1], last[2]};
    }

    bool empty() const
    {
        std::array<__m256, sizeof(WarmLoad<float>) / sizeof(float)> rows;
        std::memcpy(rows.data(), static_cast<const WarmLoad<FloatLane8>*>(&load), sizeof(rows));
        __m256 all = rows[0];
        for (size_t k = 1; k < rows.size(); ++k) all = _mm256_or_ps(all, rows[k]);
        return _mm256_movemask_ps(_mm256_cmp_ps(all, _mm256_setzero_ps(), _CMP_NEQ_UQ)) == 0;
    }

    // Импульсы для следующего кадра — обратно в касания, только живые полосы.
    void store(PairList& list, bool rolling) const
    {
        const auto tangent = load.tangent1 * patch.t1 + load.tangent2 * patch.t2;
        const Tile rows = transpose({load.normal[0], load.normal[1], load.normal[2], load.normal[3], tangent.x, tangent.y, tangent.z, load.twist});
        for (int k = 0; k < liveLanes; ++k) {
            Contact& contact = list.contacts[size_t(contactIds[k])];
            std::memcpy(static_cast<void*>(&contact.load), &rows[k], sizeof(FloatLane8));
            if (rolling) contact.rolling = {load.rolling.x[k], load.rolling.y[k], load.rolling.z[k]};
        }
    }

    template<Pass pass>
    void solve(StepArray<BodyState>& states, const Step& step)
    {
        if ((pass == Pass::warm || pass == Pass::relax) && idle) return;
        auto lanesA = gatherBodies<pass != Pass::warm>(states, a), lanesB = gatherBodies<pass != Pass::warm>(states, b);
        const unsigned parted = kernel<pass>(patch, load, lanesA, lanesB, step, pointCount);
        scatterBodies(states, a, lanesA, writeMaskA), scatterBodies(states, b, lanesB, writeMaskB);
        if (parted) scatterPoses(states, a, lanesA, writeMaskA & parted), scatterPoses(states, b, lanesB, writeMaskB & parted);
        if (pass != Pass::warm) idle = empty();
    }
};

// Проход как постоянная шаблона: ядро для каждого прохода собирается отдельно, без ветвлений внутри.
template<class Act>
void forPass(Pass pass, const Act& act)
{
    switch (pass) {
    case Pass::warm: act(std::integral_constant<Pass, Pass::warm>{}); break;
    case Pass::push: act(std::integral_constant<Pass, Pass::push>{}); break;
    case Pass::relax: act(std::integral_constant<Pass, Pass::relax>{}); break;
    case Pass::bounce: act(std::integral_constant<Pass, Pass::bounce>{}); break;
    }
}

class PacketSolver final : public WideSolver {
public:
    PacketSolver(PairList& list, const ContactSchedule& graph, const Step& step)
        : m_wideContacts(int(graph.wideContacts)), m_rolling(step.rolling > 0), m_packets(graph.packets), m_graph(graph)
    {
        list.scalar.resize(graph.scalars);
        const auto minimum = list.contacts.size() < kParallelContacts ? graph.batches.size() + 1 : kParallelPackets;
        ColorPass{list.task}.run(FrameStage::pack, graph.batches.size(), minimum, 4, [&](size_t begin, size_t end) {
            for (size_t i = begin; i < end; ++i) {
                const Batch& batch = graph.batches[i];
                if (batch.packet >= 0) m_packets.make(size_t(batch.packet)).prepare(batch, list, step);
                else for (int k = 0; k < batch.count; ++k) prepareScalar(list, step, batch.contact[size_t(k)], batch.scalar + k);
            }
        });
    }

    int wideContacts() const override { return m_wideContacts; }

    void run(PairList& list, StepArray<BodyState>& states, const Step& step, Pass pass, ColorPass& round) override
    {
        forPass(pass, [&](auto phase) {
            round.contacts(m_graph, [&](size_t begin, size_t end) {
                solveBatches<decltype(phase)::value>(list, states, step, begin, end);
            });
        });
    }

    // Подвижные тела подряд — по восемь, остаток поштучно; тела островов сдвигают их задания.
    void move(StepArray<BodyState>& states, const StepArray<BodySolverData>& data, float h, float maxSpin, ColorPass& round) override
    {
        round.move(data.size(), [&](size_t i, size_t last) {
            while (i < last) {
                if (!data[i].moving || data[i].island) { ++i; continue; }
                if (data[i].fastRotation) { integratePosition(states[i], h, spinLimit(data[i], maxSpin)); ++i; continue; }
                size_t end = i + 1;
                while (end < last && data[end].moving && !data[end].island && !data[end].fastRotation) ++end;
                for (; i + 8 <= end; i += 8) advanceEightPoses(states, int(i), h, maxSpin);
                for (; i < end; ++i) integratePosition(states[i], h, maxSpin);
            }
        });
    }

    void finish(PairList& list) override
    {
        const auto minimum = list.contacts.size() < kParallelContacts ? m_packets.size() + 1 : kParallelPackets;
        ColorPass{list.task}.run(FrameStage::unpack, m_packets.size(), minimum, 8, [&](size_t begin, size_t end) {
            for (size_t i = begin; i < end; ++i) m_packets[i].store(list, m_rolling);
        });
        for (const ScalarContactConstraint& constraint : list.scalar) storeScalar(list, constraint);
    }

    void lessen(const PairList& list, const EnergyGuard& guard) override
    {
        for (size_t i = 0; i < m_packets.size(); ++i) {
            FloatLane8 share;
            for (int k = 0; k < 8; ++k) share[k] = guard.share(list.edges[size_t(m_packets[i].contactIds[size_t(k)])]);
            m_packets[i].load.scale(share);
        }
    }

private:
    template<Pass pass>
    void solveBatches(PairList& list, StepArray<BodyState>& states, const Step& step, size_t begin, size_t end)
    {
        for (size_t i = begin; i < end; ++i) {
            const Batch& batch = m_graph.batches[i];
            if (batch.packet >= 0) m_packets[size_t(batch.packet)].solve<pass>(states, step);
            else for (int k = 0; k < batch.count; ++k) scalarKernel<pass>(list.scalar[size_t(batch.scalar + k)], states, step);
        }
    }

    int m_wideContacts = 0;
    bool m_rolling = false;
    RawArray<Packet> m_packets;
    const ContactSchedule& m_graph;
};

} // namespace

std::unique_ptr<WideSolver> makeWide(PairList& list, const ContactSchedule& graph, const Step& step)
{
    return std::make_unique<PacketSolver>(list, graph, step);
}

} // namespace kp::boxstep
