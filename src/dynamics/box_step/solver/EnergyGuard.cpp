#include "EnergyGuard.h"

#include <algorithm>
#include <cmath>

namespace kp::boxstep {
namespace {

constexpr double kRounding = 1e-5; // доля энергии острова: на столько её меняет округление float за подшаг
constexpr int kRun = 64;           // тел в отрезке, не больше: отрезки считаются врозь, и сумма не зависит от числа потоков

} // namespace

EnergyGuard::EnergyGuard(const PairList& list, const std::vector<Body>& bodies, const JointSet& joints, const Islands& islands)
    : m_islands(islands), m_share(bodies.size(), 1.0f)
{
    StepArray<char> powered(bodies.size(), 0);
    for (const ContactEdge& edge : list.edges)
        if (edge.solved() && ((!edge.dynamicA && isDriven(bodies[size_t(edge.a)])) || (!edge.dynamicB && isDriven(bodies[size_t(edge.b)])))) powered[size_t(islands.of(edge))] = 1;
    for (const Joint& joint : joints)
        if (joint.holds()) powered[size_t(islands.of(joint.a))] = powered[size_t(islands.of(joint.b))] = 1;
    for (int i = 0; i < int(bodies.size()); ++i) {
        const BodySolverData& data = list.data[size_t(i)];
        const int home = islands.of(i);
        if (!data.dynamic || data.island || !islands.touched(i) || powered[size_t(home)]) continue;
        if (m_runs.empty()) m_movers.resize(bodies.size()), m_free.resize(bodies.size()), m_whole.resize(bodies.size());
        if (m_runs.empty() || m_runs.back().home != home || m_runs.back().end != i || i - m_runs.back().begin == kRun) m_runs.push_back({home, i, i});
        m_runs.back().end = i + 1;
        const Quaternion& q = bodies[size_t(i)].orientation;
        Mover& mover = m_movers[size_t(i)];
        mover.mass = 1 / data.invMass, mover.inertia = data.principal, mover.pose = {{float(q.x), float(q.y), float(q.z)}, float(q.w)}, mover.dv = data.dv, mover.dw = data.dw;
    }
    m_parts.resize(m_runs.size());
}

float EnergyGuard::Mover::product(F3 a, F3 turnA, F3 b, F3 turnB) const
{
    if (inertia.x != inertia.y || inertia.y != inertia.z) turnA = pose.inverse(turnA), turnB = pose.inverse(turnB);
    return mass * a.dot(b) + (inertia.x * turnA.x * turnB.x + inertia.y * turnA.y * turnB.y + inertia.z * turnA.z * turnB.z);
}

void EnergyGuard::remember(const StepArray<BodyState>& states, size_t begin, size_t end)
{
    if (m_runs.empty()) return;
    for (size_t i = begin; i < end; ++i) {
        Mover& mover = m_movers[i];
        if (!(mover.mass > 0)) continue;
        const F3 v = states[i].v - mover.dv, w = states[i].w - mover.dw;
        m_free[i] = {states[i].v, states[i].w}, mover.before = mover.product(v, w, v, w);
    }
}

// Удвоенный прирост энергии тела — v² − 2 v · δ − v₋², где v₋ и v — скорости до сил и после касаний: сдвиг за подшаг — h v, и работа сил на нём — v · δ.
EnergyGuard::Sums EnergyGuard::weigh(const Run& run, const StepArray<BodyState>& states) const
{
    Sums sums;
    for (size_t i = size_t(run.begin); i < size_t(run.end); ++i) {
        const Mover& mover = m_movers[i];
        const F3 v = states[i].v, w = states[i].w;
        sums.grown += double(mover.product(v, w, v - mover.dv * 2, w - mover.dw * 2)) - double(mover.before), sums.before += double(mover.before);
    }
    return sums;
}

bool EnergyGuard::settle(StepArray<BodyState>& states, const ColorPass& round)
{
    if (m_runs.empty()) return false;
    round.run(FrameStage::energy, m_runs.size(), 2, 1, [&](size_t begin, size_t end) {
        for (size_t k = begin; k < end; ++k) m_parts[k] = weigh(m_runs[k], states);
    });
    // Корень — меньшее тело острова: с него начинается первый отрезок.
    const auto first = [&](size_t k) { return m_runs[k].begin == m_runs[k].home; };
    for (size_t k = 0; k < m_runs.size(); ++k) {
        Sums& whole = m_whole[size_t(m_runs[k].home)];
        if (first(k)) whole = {};
        whole.grown += m_parts[k].grown, whole.before += m_parts[k].before;
    }
    bool lessened = false;
    for (size_t k = 0; k < m_runs.size(); ++k) {
        if (!first(k)) continue;
        const Sums& whole = m_whole[size_t(m_runs[k].home)];
        float& share = m_share[size_t(m_runs[k].home)] = 1;
        if (whole.grown > kRounding * std::abs(whole.before)) share = lessen(k, states), lessened = true;
    }
    return lessened;
}

// Наибольшая доля s импульсов острова, с которой энергия не растёт: s² p² + 2 s p · v₋ = δ², p — прибавка скоростей от касаний.
float EnergyGuard::lessen(size_t first, StepArray<BodyState>& states) const
{
    const int home = m_runs[first].home;
    const auto each = [&](const auto& act) {
        for (size_t k = first; k < m_runs.size(); ++k)
            for (size_t i = size_t(m_runs[k].begin); m_runs[k].home == home && i < size_t(m_runs[k].end); ++i) act(m_movers[i], m_free[i], states[i]);
    };
    double pp = 0, pv = 0, dd = 0;
    each([&](const Mover& mover, const Motion& free, const BodyState& now) {
        const F3 p = now.v - free.v, turned = now.w - free.w;
        pp += double(mover.product(p, turned, p, turned)), pv += double(mover.product(p, turned, free.v - mover.dv, free.w - mover.dw)), dd += double(mover.product(mover.dv, mover.dw, mover.dv, mover.dw));
    });
    const double root = std::sqrt(pv * pv + pp * dd);
    const float share = float(std::min(1.0, pv > 0 ? dd / (root + pv) : (root - pv) / pp));
    each([&](const Mover&, const Motion& free, BodyState& now) { now.v = free.v + share * (now.v - free.v), now.w = free.w + share * (now.w - free.w); });
    return share;
}

} // namespace kp::boxstep
