// Проходы по касаниям, восемь площадок одной командой (sequential_impulse/), как contact_solver_wide.inl у
// Box3D. Восемь площадок без общих подвижных тел — пачка (Packet): число каждой площадки лежит в своей полосе
// регистра, а формулы — те же ContactKernel.hpp, что у поштучного решателя. Тела читаются в полосы и
// пишутся обратно транспонированием 8 × 8 (b3GatherBodies, b3ScatterBodies). Точный решатель островов
// (cone_solver/) здесь не участвует.
//
// Порядок файла: перенос тел между массивом состояний и полосами; сборка пачки из касаний; сама пачка
// (Packet); решатель PacketSolver, который обходит пачки по расписанию.

#include "WideContactSolver.hpp"
#include "ContactKernel.hpp"
#include "ContactMasses.hpp"
#include "ScalarContactSolver.hpp"
#include "EnergyGuard.hpp"
#include "SchedulePass.hpp"
#include "body/PoseIntegration.hpp"
#include "dynamics/ContactNow.hpp"

#include <algorithm>
#include <cstring>

namespace kp {
namespace {

constexpr int kLanes = 8;
constexpr unsigned kAllLanes = 255;
constexpr size_t kPackBatchesPerJob = 4;   // пачек на задание потоков при подготовке
constexpr size_t kUnpackPacketsPerJob = 8; // пачек на задание потоков при возврате импульсов

using Tile = std::array<FloatLane8, 8>;                  // восемь строк по восемь чисел
using LaneBodyIds = std::array<int, kLanes>;             // номер тела в каждой полосе
using LaneContacts = std::array<const Contact*, kLanes>; // касание в каждой полосе

// Перенос тел между массивом состояний и полосами

// Транспонирование 8 × 8, как в simd_avx2.h у Box3D: строки (по одному телу или касанию) становятся столбцами
// (по одному числу у всех восьми). Три шага: числа соседних строк чередуются, затем пары пар, затем половины
// регистров.
KP_FORCE_INLINE Tile transpose(const Tile& rows) {
#ifndef __AVX2__
    Tile columns;
    for (int i = 0; i < 8; ++i)
        for (int j = 0; j < 8; ++j) columns[j][i] = rows[i][j];
    return columns;
#else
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
#endif
}

// Раскладка BodyState, на которую рассчитаны блоки ниже: скорости и приращения позы — по 32 байта.
static_assert(offsetof(BodyState, linearVelocity) == 0 && offsetof(BodyState, angularVelocity) == 16);
// Запись скоростей и поз кладёт нули в поля …Padding: такие же ставит конструктор состояния.
static_assert(offsetof(BodyState, linearVelocityPadding) == 12 && offsetof(BodyState, angularVelocityPadding) == 28 &&
              offsetof(BodyState, deltaPositionPadding) == 44);
static_assert(BodyState{}.linearVelocityPadding == 0 && BodyState{}.angularVelocityPadding == 0 &&
              BodyState{}.deltaPositionPadding == 0);
static_assert(sizeof(BodyState) == 16 * sizeof(float) && offsetof(BodyState, deltaPosition) == 32 &&
              offsetof(BodyState, deltaRotation) == 48);
static_assert(std::is_trivially_copyable_v<BodyState> && alignof(BodyState) >= alignof(FloatLane8));

// Один из двух блоков по 32 байта каждого из восьми тел — в восемь столбцов. Постоянное смещение offset
// позволяет передать блоки в транспонирование без копии массива на стеке.
template<size_t offset>
KP_FORCE_INLINE Tile gatherBlock(const StepArray<BodyState>& states, const LaneBodyIds& bodies) {
    static_assert(offset + sizeof(FloatLane8) <= sizeof(BodyState));
    const auto read = [&](int lane) {
        FloatLane8 block;
        const auto* bytes = reinterpret_cast<const unsigned char*>(&states[bodies[lane]]);
        std::memcpy(&block, bytes + offset, sizeof(block));
        return block;
    };
    return transpose({read(0), read(1), read(2), read(3), read(4), read(5), read(6), read(7)});
}

// Состояния восьми тел — в полосы. Позы читаются не всегда: тёплому старту они не нужны.
template<bool withPose>
KP_FORCE_INLINE LaneBodyState<FloatLane8> gatherBodies(const StepArray<BodyState>& states, const LaneBodyIds& bodies) {
    const Tile velocity = gatherBlock<0>(states, bodies);
    LaneBodyState<FloatLane8> lanes{};
    lanes.linearVelocity = {velocity[0], velocity[1], velocity[2]};
    lanes.angularVelocity = {velocity[4], velocity[5], velocity[6]};
    if constexpr (withPose) {
        const Tile pose = gatherBlock<offsetof(BodyState, deltaPosition)>(states, bodies);
        lanes.deltaPosition = {pose[0], pose[1], pose[2]};
        lanes.deltaRotation = {{pose[4], pose[5], pose[6]}, pose[7]};
    }
    return lanes;
}

// Скорости обратно — только телам из writeMask: у неподвижных тел и у повторных полос неполной пачки писать
// нечего.
KP_FORCE_INLINE void scatterBodies(StepArray<BodyState>& states, const LaneBodyIds& bodies,
                                   const LaneBodyState<FloatLane8>& lanes, unsigned writeMask) {
    if (writeMask == 0) return;
    const Tile rows = transpose({lanes.linearVelocity.x, lanes.linearVelocity.y, lanes.linearVelocity.z, FloatLane8{},
                                 lanes.angularVelocity.x, lanes.angularVelocity.y, lanes.angularVelocity.z,
                                 FloatLane8{}});
    const auto store = [&](int lane) {
        std::memcpy(static_cast<void*>(&states[bodies[lane]]), &rows[lane], sizeof(FloatLane8));
    };
    if (writeMask == kAllLanes) {
        store(0);
        store(1);
        store(2);
        store(3);
        store(4);
        store(5);
        store(6);
        store(7);
        return;
    }
    for (int lane = 0; lane < kLanes; ++lane)
        if (writeMask & (1u << lane)) store(lane);
}

// Приращения поз обратно — тем же способом, только телам из writeMask.
KP_FORCE_INLINE void scatterPoses(StepArray<BodyState>& states, const LaneBodyIds& bodies,
                                  const LaneBodyState<FloatLane8>& lanes, unsigned writeMask) {
    const Tile rows = transpose({lanes.deltaPosition.x, lanes.deltaPosition.y, lanes.deltaPosition.z, FloatLane8{},
                                 lanes.deltaRotation.vectorPart.x, lanes.deltaRotation.vectorPart.y,
                                 lanes.deltaRotation.vectorPart.z, lanes.deltaRotation.scalarPart});
    for (int lane = 0; lane < kLanes; ++lane)
        if (writeMask & (1u << lane))
            std::memcpy(reinterpret_cast<unsigned char*>(&states[bodies[lane]]) + offsetof(BodyState, deltaPosition),
                        &rows[lane], sizeof(FloatLane8));
}

// Сдвигает позы восьми тел first … first + 7: тела независимы, порядок номеров прежний. Если advancePose
// укоротил чьи-то скорости до предела, их записывают обратно вместе с позами.
void advanceEightPoses(StepArray<BodyState>& states, int first, float h, float maxSpin) {
    const LaneBodyIds bodies{first, first + 1, first + 2, first + 3, first + 4, first + 5, first + 6, first + 7};
    auto lanes = gatherBodies<true>(states, bodies);
    if (advancePose(lanes, h, maxSpin)) scatterBodies(states, bodies, lanes, kAllLanes);
    scatterPoses(states, bodies, lanes, kAllLanes);
}

// Тело, чью позу сдвигает общий подшаг; тела островов точного решателя двигают их задания.
bool movesInSharedSubstep(const BodySolverData& body) { return body.isMovable && !body.isInConeIsland; }

// Сдвигает позы тел [first, last): обычные тела подряд — по восемь, остаток и тела с быстрым вращением —
// поштучно.
void advancePoses(StepArray<BodyState>& states, const StepArray<BodySolverData>& data, size_t first, size_t last,
                  float h, float maxSpin) {
    size_t i = first;
    while (i < last) {
        if (!movesInSharedSubstep(data[i])) {
            ++i;
            continue;
        }
        if (data[i].fastRotation) {
            integratePose(states[i], h, spinLimit(data[i], maxSpin));
            ++i;
            continue;
        }
        size_t end = i + 1;
        while (end < last && movesInSharedSubstep(data[end]) && !data[end].fastRotation) ++end;
        for (; i + kLanes <= end; i += kLanes) advanceEightPoses(states, int(i), h, maxSpin);
        for (; i < end; ++i) integratePose(states[i], h, maxSpin);
    }
}

// Сборка пачки из касаний

// Обратная инерция и масса тел всех полос. Возвращает полосы, где тело имеет массу.
unsigned packBodyMasses(Symmetric<FloatLane8>& inverseInertia, FloatLane8& inverseMass, const LaneBodyIds& bodies,
                        const BodySolverData* data) {
    static_assert(offsetof(BodySolverData, inverseInertia) == 0 &&
                  offsetof(BodySolverData, inverseMass) == 6 * sizeof(float));
    Tile rows;
    for (int k = 0; k < kLanes; ++k) std::memcpy(&rows[k], &data[bodies[k]], sizeof(FloatLane8));
    const Tile columns = transpose(rows);
    inverseInertia = {columns[0], columns[1], columns[2], columns[3], columns[4], columns[5]};
    inverseMass = columns[6];
    return lanesOf(inverseMass > FloatLane8{});
}

// Восемь касаний: по 32 байта записи с места offset — в восемь столбцов.
template<size_t offset> KP_FORCE_INLINE Tile columnsOf(const LaneContacts& contacts) {
    static_assert(offset % sizeof(FloatLane8) == 0 && offset + sizeof(FloatLane8) <= sizeof(Contact));
    Tile rows;
    for (int k = 0; k < kLanes; ++k)
        std::memcpy(&rows[k], reinterpret_cast<const unsigned char*>(contacts[k]) + offset, sizeof(FloatLane8));
    return transpose(rows);
}
// Раскладка касания, на которую рассчитаны чтения выше: за нормалью идёт friction, точка и сохранённый импульс
// занимают по 32 байта.
static_assert(offsetof(Contact, friction) == 44 && sizeof(PointInput<float>) == sizeof(FloatLane8));
static_assert(offsetof(StoredImpulse, tangent) == 16 && offsetof(StoredImpulse, twist) == 28 &&
              sizeof(StoredImpulse) == sizeof(FloatLane8));

template<int index> KP_FORCE_INLINE void packPoint(ConstraintPoint<FloatLane8>& out, const LaneContacts& contacts) {
    const Tile columns = columnsOf<offsetof(Contact, points) + index * sizeof(PointInput<float>)>(contacts);
    out.armA = {columns[0], columns[1], columns[2]};
    out.armB = {columns[3], columns[4], columns[5]};
    out.separation = columns[6];
}

// hasNoImpulses читает импульсы пачки как массив полос, поэтому в записи не должно быть заполнения.
static_assert(sizeof(ContactImpulses<FloatLane8>) == kLanes * sizeof(ContactImpulses<float>));

// Пачка из восьми площадок: ни одно подвижное тело не встречается в ней дважды.
struct Packet {
    Patch<FloatLane8> patch;
    ContactImpulses<FloatLane8> impulses;
    LaneBodyIds bodyA{}, bodyB{}, contactIds{}; // тела и касание каждой полосы
    unsigned writeMaskA{}, writeMaskB{};        // полосы, где тело a (b) подвижное и полоса настоящая
    int pointCount{};                           // наибольшее число точек среди полос
    int liveLanes{};                            // настоящих полос; остальные повторяют последнюю
    FloatLane8 drift{};                         // м: путь пары с тех пор, как найдена её площадка (driftOf)
    // Ни у одной площадки нет импульса: тёплый старт пуст, расслаблять нечего.
    bool idle{};

    void prepare(const ContactBatch& batch, const ContactList& list, const SubstepSettings& step) {
        patch = {}; // массы копятся суммами, а пачку посреди кадра собирают снова
        pointCount = 0;
        FloatLane8 pointCounts;
        const LaneContacts contacts = pickContacts(batch, list, pointCounts);
        const unsigned live = (1u << liveLanes) - 1;
        writeMaskA = live & packBodyMasses(patch.inverseInertiaA, patch.inverseMassA, bodyA, list.bodyData.data());
        writeMaskB = live & packBodyMasses(patch.inverseInertiaB, patch.inverseMassB, bodyB, list.bodyData.data());
        gatherSurface(contacts);
        gatherPoints(contacts);
        prepareMasses(patch, pointCounts, pointCount);
        const bool rolling = step.rollingResistance > 0;
        if (rolling) prepareRolling(patch);
        gatherImpulses(contacts, rolling);
        idle = hasNoImpulses();
    }

    template<SolverPass pass> void solve(StepArray<BodyState>& states, const SubstepSettings& step) {
        if ((pass == SolverPass::WarmStart || pass == SolverPass::Relax) && idle) return;
        auto lanesA = gatherBodies<pass != SolverPass::WarmStart>(states, bodyA);
        auto lanesB = gatherBodies<pass != SolverPass::WarmStart>(states, bodyB);
        const unsigned moved = runPass<pass>(patch, impulses, lanesA, lanesB, step, pointCount);
        scatterBodies(states, bodyA, lanesA, writeMaskA);
        scatterBodies(states, bodyB, lanesB, writeMaskB);
        if (moved) {
            scatterPoses(states, bodyA, lanesA, writeMaskA & moved);
            scatterPoses(states, bodyB, lanesB, writeMaskB & moved);
        }
        if (pass != SolverPass::WarmStart) idle = hasNoImpulses();
        if constexpr (pass == SolverPass::PushOut) drift += driftOf(patch, lanesA, lanesB, step.h);
    }

    // Ищет заново площадки пар, которые от них ушли; пачка собирается снова, только если хоть одна сменилась.
    void renewDrifted(const ContactBatch& batch, ContactList& list, const std::vector<Body>& bodies,
                      const StepArray<BodyState>& states, const SubstepSettings& step) {
        const unsigned drifted = lanesOf(drift > splat<FloatLane8>(kMostDrift)) & ((1u << liveLanes) - 1);
        if (!drifted) return;

        store(list, step.rollingResistance > 0);
        bool isRenewed = false;
        for (int k = 0; k < liveLanes; ++k) {
            const size_t contact = size_t(contactIds[k]);
            if (!(drifted & (1u << k)) || !renewContact(list, contact, bodies, states)) continue;
            drift[k] = 0;
            isRenewed = true;
        }
        if (isRenewed) prepare(batch, list, step);
    }

    // Импульсы для следующего кадра — обратно в касания, только настоящих полос.
    void store(ContactList& list, bool rolling) const {
        const auto tangent = impulses.tangent1 * patch.tangent1 + impulses.tangent2 * patch.tangent2;
        const Tile rows = transpose({impulses.normal[0], impulses.normal[1], impulses.normal[2], impulses.normal[3],
                                     tangent.x, tangent.y, tangent.z, impulses.twist});
        for (int k = 0; k < liveLanes; ++k) {
            Contact& contact = list.contacts[contactIds[k]];
            std::memcpy(static_cast<void*>(&contact.impulse), &rows[k], sizeof(FloatLane8));
            if (rolling) contact.rollingImpulse = {impulses.rolling.x[k], impulses.rolling.y[k], impulses.rolling.z[k]};
        }
    }

    // Читает касания пачки по полосам: запоминает номера касаний и тел, наибольшее число точек и число точек
    // в каждой полосе. Неполная пачка повторяет последнее касание в лишних полосах: вход допустимый, а писать
    // из этих полос ничего не надо.
    LaneContacts pickContacts(const ContactBatch& batch, const ContactList& list, FloatLane8& pointCounts) {
        liveLanes = batch.contactCount;
        contactIds = batch.contact;
        std::fill(contactIds.begin() + liveLanes, contactIds.end(), contactIds[liveLanes - 1]);
        LaneContacts contacts;
        for (int k = 0; k < kLanes; ++k) {
            const Contact& contact = list.contacts[contactIds[k]];
            contacts[k] = &contact;
            bodyA[k] = contact.a();
            bodyB[k] = contact.b();
            pointCount = std::max(pointCount, int(contact.pointCount));
            pointCounts[k] = float(contact.pointCount);
        }
        return contacts;
    }

    // Нормаль и трение площадки; касательные строятся по нормали.
    void gatherSurface(const LaneContacts& contacts) {
        const Tile surface = columnsOf<offsetof(Contact, normal)>(contacts);
        patch.normal = {surface[0], surface[1], surface[2]};
        patch.friction = surface[3];
        patch.tangent1 = tangentOf(patch.normal);
        patch.tangent2 = patch.tangent1.cross(patch.normal);
    }

    // Третья и четвёртая точки читаются, только если они есть хотя бы в одной полосе.
    void gatherPoints(const LaneContacts& contacts) {
        packPoint<0>(patch.points[0], contacts);
        packPoint<1>(patch.points[1], contacts);
        if (pointCount > 2) {
            packPoint<2>(patch.points[2], contacts);
            packPoint<3>(patch.points[3], contacts);
        }
    }

    // Касательный импульс хранится вектором в мире: площадка берёт его проекции на свои касательные.
    void gatherImpulses(const LaneContacts& contacts, bool rolling) {
        const Tile stored = columnsOf<offsetof(Contact, impulse)>(contacts);
        const LaneVector<FloatLane8> tangent{stored[4], stored[5], stored[6]};
        for (int i = 0; i < 4; ++i) impulses.normal[i] = stored[i];
        impulses.tangent1 = patch.tangent1.dot(tangent);
        impulses.tangent2 = patch.tangent2.dot(tangent);
        impulses.twist = stored[7];
        if (!rolling) return;
        const Tile last = columnsOf<offsetof(Contact, rollingImpulse)>(contacts);
        impulses.rolling = {last[0], last[1], last[2]};
    }

    // Все накопленные импульсы пачки равны нулю; нечисло нулём не считается.
    bool hasNoImpulses() const {
        std::array<FloatLane8, sizeof(ContactImpulses<float>) / sizeof(float)> rows;
        std::memcpy(rows.data(), static_cast<const ContactImpulses<FloatLane8>*>(&impulses), sizeof(rows));
        FloatMask8 isNonZero{};
        for (const FloatLane8& row : rows) isNonZero |= row != FloatLane8{};
        return !anyLane(isNonZero);
    }
};

// Сколько единиц работы нужно, чтобы делить её между потоками. Касаний мало — раздать работу дороже, чем
// сделать её, и требуемое число больше самой работы.
size_t minimumJobsForThreads(const ContactList& list, size_t jobs) {
    return list.contacts.size() < kParallelContacts ? jobs + 1 : kParallelPackets;
}

class PacketSolver final : public WideContactSolver {
public:
    PacketSolver(ContactList& list, const ContactSchedule& schedule, const SubstepSettings& step)
        : m_wideContacts(int(schedule.wideContacts)),
          m_rolling(step.rollingResistance > 0),
          m_packets(schedule.packets),
          m_schedule(schedule) {
        list.scalarConstraints.resize(schedule.scalars);
        const size_t minimum = minimumJobsForThreads(list, schedule.batches.size());
        StageRunner{list.scheduler}.run(FrameStage::Pack, schedule.batches.size(), minimum, kPackBatchesPerJob,
                                        [&](size_t begin, size_t end) {
                                            for (size_t i = begin; i < end; ++i)
                                                prepareBatch(schedule.batches[i], list, step);
                                        });
    }

    int wideContacts() const override { return m_wideContacts; }

    void run(ContactList& list, StepArray<BodyState>& states, const SubstepSettings& step, SolverPass pass,
             StageRunner& runner) override {
        withPass(pass, [&](auto phase) {
            forEachLevel(runner, m_schedule, [&](size_t begin, size_t end) {
                solveBatches<decltype(phase)::value>(list, states, step, begin, end);
            });
        });
    }

    void renewDrifted(ContactList& list, const std::vector<Body>& bodies, const StepArray<BodyState>& states,
                      const SubstepSettings& step, StageRunner& runner) override {
        const size_t minimum = minimumJobsForThreads(list, m_schedule.batches.size());
        runner.run(FrameStage::Renew, m_schedule.batches.size(), minimum, kPackBatchesPerJob,
                   [&](size_t begin, size_t end) {
                       for (size_t i = begin; i < end; ++i)
                           renewBatch(m_schedule.batches[i], list, bodies, states, step);
                   });
    }

    void integratePoses(StepArray<BodyState>& states, const StepArray<BodySolverData>& data, float h, float maxSpin,
                        StageRunner& runner) override {
        runner.runMotion(data.size(),
                         [&](size_t first, size_t last) { advancePoses(states, data, first, last, h, maxSpin); });
    }

    void scaleImpulses(const ContactList& list, const EnergyGuard& guard) override {
        for (size_t i = 0; i < m_packets.size(); ++i) {
            FloatLane8 share;
            for (int k = 0; k < kLanes; ++k) share[k] = guard.impulseFraction(list.edges[m_packets[i].contactIds[k]]);
            m_packets[i].impulses.scale(share);
        }
    }

    void storeImpulses(ContactList& list) override {
        const size_t minimum = minimumJobsForThreads(list, m_packets.size());
        StageRunner{list.scheduler}.run(FrameStage::Unpack, m_packets.size(), minimum, kUnpackPacketsPerJob,
                                        [&](size_t begin, size_t end) {
                                            for (size_t i = begin; i < end; ++i) m_packets[i].store(list, m_rolling);
                                        });
        for (const ScalarContactConstraint& constraint : list.scalarConstraints) storeScalarImpulses(list, constraint);
    }

private:
    // Пачка из восьми касаний — в Packet; короткая — в площадки поштучного решателя.
    void prepareBatch(const ContactBatch& batch, ContactList& list, const SubstepSettings& step) {
        if (batch.packetIndex >= 0) {
            m_packets.make(size_t(batch.packetIndex)).prepare(batch, list, step);
            return;
        }
        for (int k = 0; k < batch.contactCount; ++k) prepareScalar(list, step, batch.contact[k], batch.firstScalar + k);
    }

    void renewBatch(const ContactBatch& batch, ContactList& list, const std::vector<Body>& bodies,
                    const StepArray<BodyState>& states, const SubstepSettings& step) {
        if (batch.packetIndex >= 0) return m_packets[batch.packetIndex].renewDrifted(batch, list, bodies, states, step);
        for (int k = 0; k < batch.contactCount; ++k) renewScalar(list, bodies, states, step, batch.firstScalar + k);
    }

    template<SolverPass pass> void solveBatches(ContactList& list, StepArray<BodyState>& states,
                                                const SubstepSettings& step, size_t begin, size_t end) {
        for (size_t i = begin; i < end; ++i) {
            const ContactBatch& batch = m_schedule.batches[i];
            if (batch.packetIndex >= 0)
                m_packets[batch.packetIndex].solve<pass>(states, step);
            else
                for (int k = 0; k < batch.contactCount; ++k)
                    scalarKernel<pass>(list.scalarConstraints[batch.firstScalar + k], states, step);
        }
    }

    int m_wideContacts = 0;
    bool m_rolling = false;
    RawArray<Packet> m_packets;
    const ContactSchedule& m_schedule;
};

} // namespace

std::unique_ptr<WideContactSolver> makeWideContactSolver(ContactList& list, const ContactSchedule& schedule,
                                                         const SubstepSettings& step) {
    return std::make_unique<PacketSolver>(list, schedule, step);
}

} // namespace kp
