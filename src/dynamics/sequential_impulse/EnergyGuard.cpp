// Страховка энергии (EnergyGuard.hpp). Тела острова разбиты на отрезки, суммы считаются по отрезкам порознь и
// складываются в порядке номеров: ответ не зависит от числа потоков.
#include "EnergyGuard.hpp"

#include <algorithm>
#include <cmath>

namespace kp {
namespace {

constexpr double kRoundingTolerance = 1e-5; // доля энергии острова: на столько её за подшаг меняет округление
constexpr int kBodiesPerRun = 64;           // тел в отрезке не больше: отрезки считаются врозь
constexpr size_t kMinRunsForThreads = 2;    // меньше отрезков — суммы считаются в одном потоке
constexpr size_t kRunsPerJob = 1;

// Острова, где энергию вправе прибавить привод: с движущейся опорой и с работающими сочленениями.
StepArray<char> markPoweredIslands(const ContactList& list, const std::vector<Body>& bodies, const JointSet& joints,
                                   const Islands& islands) {
    StepArray<char> powered(bodies.size(), 0);
    for (const ContactEdge& edge : list.edges) {
        if (!edge.isActive()) continue;
        const bool drivenA = !edge.isActiveA && isDriven(bodies[edge.a]);
        const bool drivenB = !edge.isActiveB && isDriven(bodies[edge.b]);
        if (drivenA || drivenB) powered[islands.of(edge)] = 1;
    }
    for (const Joint& joint : joints) {
        if (!joint.holds()) continue;
        powered[islands.of(joint.a)] = 1;
        powered[islands.of(joint.b)] = 1;
    }
    return powered;
}

} // namespace

EnergyGuard::EnergyGuard(const ContactList& list, const std::vector<Body>& bodies, const JointSet& joints,
                         const Islands& islands)
    : m_islands(islands), m_impulseFraction(bodies.size(), 1.0f) {
    const StepArray<char> powered = markPoweredIslands(list, bodies, joints, islands);
    for (int i = 0; i < int(bodies.size()); ++i) {
        const BodySolverData& data = list.bodyData[i];
        const int island = islands.of(i);
        if (!data.isDynamic || data.isInConeIsland || !islands.hasContacts(i) || powered[island]) continue;
        if (m_runs.empty()) { // память по телам нужна, только если есть хоть один проверяемый остров
            m_energies.resize(bodies.size());
            m_freeVelocities.resize(bodies.size());
            m_islandSums.resize(bodies.size());
        }
        appendToRun(island, i);
        const Quaternion& orientation = bodies[i].orientation;
        BodyEnergy& energy = m_energies[i];
        energy.mass = 1 / data.inverseMass;
        energy.inertia = data.principalInertia;
        energy.pose = {{float(orientation.x), float(orientation.y), float(orientation.z)}, float(orientation.w)};
        energy.linearGain = data.linearGain;
        energy.angularGain = data.angularGain;
    }
    m_runSums.resize(m_runs.size());
}

// Тело продолжает последний отрезок, если он того же острова, кончается на предыдущем теле и ещё не полон.
void EnergyGuard::appendToRun(int island, int body) {
    const bool extendsLast = !m_runs.empty() && m_runs.back().island == island && m_runs.back().end == body &&
                             body - m_runs.back().begin != kBodiesPerRun;
    if (!extendsLast) m_runs.push_back({island, body, body});
    m_runs.back().end = body + 1;
}

float EnergyGuard::BodyEnergy::energyProduct(Float3 linearA, Float3 angularA, Float3 linearB, Float3 angularB) const {
    if (inertia.x != inertia.y || inertia.y != inertia.z) {
        angularA = pose.rotateInverse(angularA);
        angularB = pose.rotateInverse(angularB);
    }
    return mass * linearA.dot(linearB) + (inertia.x * angularA.x * angularB.x + inertia.y * angularA.y * angularB.y +
                                          inertia.z * angularA.z * angularB.z);
}

void EnergyGuard::recordFreeVelocities(const StepArray<BodyState>& states, size_t begin, size_t end) {
    if (m_runs.empty()) return;
    for (size_t i = begin; i < end; ++i) {
        BodyEnergy& energy = m_energies[i];
        if (!(energy.mass > 0)) continue;
        const Float3 linearBefore = states[i].linearVelocity - energy.linearGain;
        const Float3 angularBefore = states[i].angularVelocity - energy.angularGain;
        m_freeVelocities[i] = {states[i].linearVelocity, states[i].angularVelocity};
        energy.before = energy.energyProduct(linearBefore, angularBefore, linearBefore, angularBefore);
    }
}

// Удвоенный прирост энергии тела — |v|² − 2 v·δ − |v₋|², где v₋ и v — скорости до сил и после касаний, δ —
// прибавка от сил: сдвиг за подшаг — h v, и работа сил на нём — v·δ.
EnergyGuard::EnergySums EnergyGuard::sumEnergyGrowth(const BodyRun& run, const StepArray<BodyState>& states) const {
    EnergySums sums;
    for (size_t i = size_t(run.begin); i < size_t(run.end); ++i) {
        const BodyEnergy& energy = m_energies[i];
        const Float3 linear = states[i].linearVelocity;
        const Float3 angular = states[i].angularVelocity;
        sums.grown += double(energy.energyProduct(linear, angular, linear - energy.linearGain * 2,
                                                  angular - energy.angularGain * 2)) -
                      double(energy.before);
        sums.before += double(energy.before);
    }
    return sums;
}

// Суммы отрезков — в сумму острова. Корень острова — его меньшее тело: с него начинается первый отрезок
// острова.
void EnergyGuard::sumByIsland() {
    for (size_t k = 0; k < m_runs.size(); ++k) {
        EnergySums& island = m_islandSums[m_runs[k].island];
        if (m_runs[k].begin == m_runs[k].island) island = {};
        island.grown += m_runSums[k].grown;
        island.before += m_runSums[k].before;
    }
}

bool EnergyGuard::limitEnergyGrowth(StepArray<BodyState>& states, const StageRunner& runner) {
    if (m_runs.empty()) return false;
    runner.run(FrameStage::Energy, m_runs.size(), kMinRunsForThreads, kRunsPerJob, [&](size_t begin, size_t end) {
        for (size_t k = begin; k < end; ++k) m_runSums[k] = sumEnergyGrowth(m_runs[k], states);
    });
    sumByIsland();

    bool shrunk = false;
    for (size_t k = 0; k < m_runs.size(); ++k) {
        if (m_runs[k].begin != m_runs[k].island) continue;
        const EnergySums& island = m_islandSums[m_runs[k].island];
        float& fraction = m_impulseFraction[m_runs[k].island];
        fraction = 1;
        // Так, а не «выросла больше»: разошедшиеся проходы дают «не число», а с ним не выполняется ни одно сравнение.
        const bool isKept = island.grown <= kRoundingTolerance * std::abs(island.before);
        if (!isKept) {
            fraction = shrinkIslandImpulses(k, states);
            shrunk = true;
        }
    }
    return shrunk;
}

// Находит наибольшую долю s импульсов острова, с которой энергия не растёт, и применяет её к скоростям тел.
// Пусть p — прибавка скорости от касаний, v₋ — скорость до сил, δ — прибавка от сил; тогда прирост энергии не
// больше нуля при
//   s² |p|² + 2 s p·v₋ ≤ |δ|²,
// то есть при s не больше большего корня этого уравнения; доля не выше единицы. В коде |p|² — pushSquared,
// p·v₋ — pushAlongVelocity, |δ|² — gainSquared; произведения взяты в норме энергии. Если проходы разошлись до
// бесконечности, такой доли нет: касания этого подшага отбрасываются, s = 0.
float EnergyGuard::shrinkIslandImpulses(size_t firstRun, StepArray<BodyState>& states) const {
    const int island = m_runs[firstRun].island;
    // Отрезки одного острова идут не подряд: между ними бывают тела других островов, поэтому смотрим каждый.
    const auto forEachBody = [&](const auto& act) {
        for (size_t k = firstRun; k < m_runs.size(); ++k)
            for (size_t i = size_t(m_runs[k].begin); m_runs[k].island == island && i < size_t(m_runs[k].end); ++i)
                act(m_energies[i], m_freeVelocities[i], states[i]);
    };
    double pushSquared = 0;
    double pushAlongVelocity = 0;
    double gainSquared = 0;
    forEachBody([&](const BodyEnergy& energy, const Velocities& freeVelocity, const BodyState& now) {
        const Float3 linearPush = now.linearVelocity - freeVelocity.linear;
        const Float3 angularPush = now.angularVelocity - freeVelocity.angular;
        pushSquared += double(energy.energyProduct(linearPush, angularPush, linearPush, angularPush));
        pushAlongVelocity += double(energy.energyProduct(linearPush, angularPush,
                                                         freeVelocity.linear - energy.linearGain,
                                                         freeVelocity.angular - energy.angularGain));
        gainSquared += double(
            energy.energyProduct(energy.linearGain, energy.angularGain, energy.linearGain, energy.angularGain));
    });
    const double root = std::sqrt(pushAlongVelocity * pushAlongVelocity + pushSquared * gainSquared);
    if (!std::isfinite(root)) {
        forEachBody([](const BodyEnergy&, const Velocities& freeVelocity, BodyState& now) {
            now.linearVelocity = freeVelocity.linear;
            now.angularVelocity = freeVelocity.angular;
        });
        return 0;
    }
    const float fraction = float(std::min(1.0, pushAlongVelocity > 0 ? gainSquared / (root + pushAlongVelocity)
                                                                     : (root - pushAlongVelocity) / pushSquared));
    forEachBody([&](const BodyEnergy&, const Velocities& freeVelocity, BodyState& now) {
        now.linearVelocity = freeVelocity.linear + fraction * (now.linearVelocity - freeVelocity.linear);
        now.angularVelocity = freeVelocity.angular + fraction * (now.angularVelocity - freeVelocity.angular);
    });
    return fraction;
}

} // namespace kp
