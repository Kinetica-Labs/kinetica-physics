// Решатель касаний пачками по восемь, как contact_solver_wide.inl у Box3D: восемь площадок одного цвета — одна пачка
// (Packet), у каждого числа площадки своя полоса AVX2. Тела собираются в полосы и возвращаются обратно
// транспонированием 8 × 8 (b3GatherBodies, b3ScatterBodies); формулы — ContactKernel.h, общие с поштучным решателем.

#include "ContactKernel.h"
#include "ContactMasses.h"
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

// Восемь соседних тел двигаются независимо, в порядке номеров.
void advanceEightPoses(StepArray<BodyState>& states, int first, float h, float maxSpin)
{
    const LaneBodies ids{first, first + 1, first + 2, first + 3, first + 4, first + 5, first + 6, first + 7};
    auto lanes = gatherBodies<true>(states, ids);
    if (advancePose(lanes, h, maxSpin)) scatterBodies(states, ids, lanes, 255);
    const Tile pose = transpose({lanes.deltaPosition.x, lanes.deltaPosition.y, lanes.deltaPosition.z, FloatLane8{},
                                 lanes.deltaRotation.v.x, lanes.deltaRotation.v.y, lanes.deltaRotation.v.z, lanes.deltaRotation.w});
    for (int lane = 0; lane < 8; ++lane) {
        auto* bytes = reinterpret_cast<unsigned char*>(&states[first + lane]);
        std::memcpy(bytes + offsetof(BodyState, deltaPosition), &pose[lane], sizeof(FloatLane8));
    }
}

// Восемь структур из float — в одну структуру из полос: поле k-й структуры уходит в полосу k.
template<class Scalar, class Wide>
void packLanes(Wide& to, const std::array<const Scalar*, 8>& from)
{
    static_assert(std::is_trivially_copyable_v<Scalar> && std::is_trivially_copyable_v<Wide> && sizeof(Wide) == 8 * sizeof(Scalar));
    static_assert(sizeof(Scalar) % sizeof(float) == 0 && sizeof(Tile) == 8 * sizeof(FloatLane8));
    auto* bytes = reinterpret_cast<unsigned char*>(&to);
    size_t offset = 0;
    for (; offset + sizeof(FloatLane8) <= sizeof(Scalar); offset += sizeof(FloatLane8)) {
        Tile rows;
        for (int k = 0; k < 8; ++k)
            std::memcpy(&rows[k], reinterpret_cast<const unsigned char*>(from[k]) + offset, sizeof(FloatLane8));
        const Tile columns = transpose(rows);
        std::memcpy(bytes + 8 * offset, columns.data(), sizeof(columns));
    }
    for (; offset < sizeof(Scalar); offset += sizeof(float)) {
        std::array<float, 8> column;
        for (int k = 0; k < 8; ++k)
            std::memcpy(&column[k], reinterpret_cast<const unsigned char*>(from[k]) + offset, sizeof(float));
        std::memcpy(bytes + 8 * offset, column.data(), sizeof(column));
    }
}
static_assert(sizeof(PatchMaterial<float>) == 21 * sizeof(float) && sizeof(WarmLoad<float>) == 10 * sizeof(float));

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

void packPoint(Point<FloatLane8>& out, const std::array<const ContactConstraint*, 8>& contacts, int index)
{
    Tile rows;
    for (int k = 0; k < 8; ++k) {
        const auto point = contacts[k]->point(index);
        static_assert(std::is_trivially_copyable_v<decltype(point)> && sizeof(point) == sizeof(FloatLane8));
        std::memcpy(&rows[k], &point, sizeof(point));
    }
    const Tile columns = transpose(rows);
    out.a = {columns[0], columns[1], columns[2]}, out.b = {columns[3], columns[4], columns[5]};
    out.separation = columns[6], out.approach = columns[7];
}

// Пачка из восьми площадок одного цвета: ни одно подвижное тело не встречается в ней дважды.
struct Packet {
    Patch<FloatLane8> patch;
    Load<FloatLane8> load;
    LaneBodies a{}, b{}, contactIds{};
    unsigned writeMaskA{}, writeMaskB{};
    int pointCount{}, liveLanes{};

    void prepare(const Batch& batch, const PairList& list)
    {
        liveLanes = batch.count;
        contactIds = batch.contact;
        // Заполняем остаток допустимым входом. Из повторных полос ничего не записываем.
        std::fill(contactIds.begin() + liveLanes, contactIds.end(), contactIds[liveLanes - 1]);
        std::array<const ContactConstraint*, 8> inputs;
        std::array<const PatchMaterial<float>*, 8> materials;
        std::array<const WarmLoad<float>*, 8> loads;
        FloatLane8 counts;
        for (int k = 0; k < 8; ++k) {
            const ContactConstraint& contact = list.contacts[contactIds[k]];
            a[k] = contact.a, b[k] = contact.b;
            pointCount = std::max(pointCount, contact.count), counts[k] = float(contact.count);
            inputs[k] = &contact, materials[k] = &contact.patch, loads[k] = &contact.load;
        }
        writeMaskA = packBodies(patch.inverseInertiaA, patch.invMassA, a, list.bodies), writeMaskB = packBodies(patch.inverseInertiaB, patch.invMassB, b, list.bodies);
        const unsigned live = (1u << liveLanes) - 1;
        writeMaskA &= live, writeMaskB &= live;
        packLanes(static_cast<PatchMaterial<FloatLane8>&>(patch), materials);
        for (int i = 0; i < pointCount; ++i) packPoint(patch.points[i], inputs, i);
        packLanes(static_cast<WarmLoad<FloatLane8>&>(load), loads);
        prepareMasses(patch, counts, pointCount);
    }

    // Импульсы для тёплого старта следующего кадра — обратно в площадки, только живые полосы.
    void store(PairList& list) const
    {
        const auto* from = reinterpret_cast<const unsigned char*>(static_cast<const WarmLoad<FloatLane8>*>(&load));
        Tile columns;
        std::memcpy(columns.data(), from, sizeof(columns));
        const Tile rows = transpose(columns);
        for (int k = 0; k < liveLanes; ++k) {
            auto* to = reinterpret_cast<unsigned char*>(&list.contacts[contactIds[k]].load);
            std::memcpy(to, &rows[k], sizeof(FloatLane8));
            for (size_t j = sizeof(FloatLane8); j < sizeof(WarmLoad<float>); j += sizeof(float))
                std::memcpy(to + j, from + 8 * j + k * sizeof(float), sizeof(float));
        }
    }

    template<Pass pass>
    void solve(StepArray<BodyState>& states, const Step& step)
    {
        auto lanesA = gatherBodies<pass != Pass::warm>(states, a), lanesB = gatherBodies<pass != Pass::warm>(states, b);
        kernel<pass>(patch, load, lanesA, lanesB, step, pointCount);
        scatterBodies(states, a, lanesA, writeMaskA), scatterBodies(states, b, lanesB, writeMaskB);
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
    PacketSolver(PairList& list, const ContactSchedule& graph) : m_packets(graph.packets), m_graph(graph)
    {
        m_wideContacts = int(list.contacts.size() - graph.scalars);
        list.scalar.resize(graph.scalars);
        const auto minimum = list.contacts.size() < kParallelContacts ? graph.batches.size() + 1 : kParallelPackets;
        ColorPass{list.task}.run(FrameStage::pack, graph.batches.size(), minimum, 4, [&](size_t begin, size_t end) {
            for (size_t i = begin; i < end; ++i) {
                const Batch& batch = graph.batches[i];
                if (batch.packet >= 0) m_packets.make(size_t(batch.packet)).prepare(batch, list);
                else for (int k = 0; k < batch.count; ++k) prepareScalar(list, batch.contact[k], batch.scalar + k);
            }
        });
    }

    int wideContacts() const override { return m_wideContacts; }

    void run(PairList& list, StepArray<BodyState>& states, const Step& step, Pass pass, ColorPass& round) override
    {
        forPass(pass, [&](auto phase) {
            round.contacts(phase, m_graph.packetStages, m_graph.sharedBatches, [&](size_t begin, size_t end) {
                solveBatches<decltype(phase)::value>(list, states, step, begin, end);
            });
        });
    }

    void solveRange(PairList& list, StepArray<BodyState>& states, const Step& step, Pass pass, size_t begin, size_t end) override
    {
        forPass(pass, [&](auto phase) { solveBatches<decltype(phase)::value>(list, states, step, begin, end); });
    }

    // Подвижные тела подряд — по восемь, остаток поштучно; тела островов сдвигают их задания.
    void move(StepArray<BodyState>& states, const StepArray<BodySolverData>& data, float h, float maxSpin, ColorPass& round) override
    {
        round.move(data.size(), [&](size_t i, size_t last) {
            while (i < last) {
                if (!data[i].moving || data[i].island) { ++i; continue; }
                size_t end = i + 1;
                while (end < last && data[end].moving && !data[end].island) ++end;
                for (; i + 8 <= end; i += 8) advanceEightPoses(states, int(i), h, maxSpin);
                for (; i < end; ++i) integratePosition(states[i], h, maxSpin);
            }
        });
    }

    void finish(PairList& list) override
    {
        const auto minimum = list.contacts.size() < kParallelContacts ? m_packets.size() + 1 : kParallelPackets;
        ColorPass{list.task}.run(FrameStage::unpack, m_packets.size(), minimum, 8, [&](size_t begin, size_t end) {
            for (size_t i = begin; i < end; ++i) m_packets[i].store(list);
        });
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

    int m_wideContacts{};
    RawArray<Packet> m_packets;
    const ContactSchedule& m_graph;
};

} // namespace

std::unique_ptr<WideSolver> makeWide(PairList& list, const ContactSchedule& graph)
{
    return std::make_unique<PacketSolver>(list, graph);
}

} // namespace kp::boxstep
