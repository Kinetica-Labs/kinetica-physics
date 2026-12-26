#include "ContactSolver.hpp"

#include "FrictionMixing.hpp"
#include "memory/StepMemory.hpp"

#include <algorithm>
#include <limits>

namespace kp {
namespace {

constexpr int kMaxIterations = 200; // чередований «нормали — трение»
// чередований, за которые поправка не убыла вдвое; с 12 карточный домик у предела трения падает
constexpr int kMaxStalled = 25;
constexpr Real kIdle = ContactRows::kIdle;

// Пары с точками контакта — по высоте самой низкой точки, снизу вверх; при равенстве — в порядке
// списка, то есть по номерам тел: порядок зависит только от самих чисел.
StepArray<const ContactPair*> bottomUp(const std::vector<ContactPair>& pairs, Vector3 up) {
    struct Ordered {
        Real height;
        const ContactPair* pair;
    };
    StepArray<Ordered> ordered;
    for (const ContactPair& pair : pairs) {
        if (pair.manifold.count == 0) continue;
        Real lowest = std::numeric_limits<Real>::infinity();
        for (int i = 0; i < pair.manifold.count; ++i) lowest = std::min(lowest, up.dot(pair.manifold.points[i].onA));
        ordered.push_back({lowest, &pair});
    }
    std::stable_sort(ordered.begin(), ordered.end(),
                     [](const Ordered& x, const Ordered& y) { return x.height < y.height; });
    StepArray<const ContactPair*> sorted;
    for (const Ordered& entry : ordered) sorted.push_back(entry.pair);
    return sorted;
}

// Строка решателя для точки p пары тел a и b.
ContactRows::Row rowOf(const ContactPair& pair, const ContactPoint& p, const Body& a, const Body& b) {
    ContactRows::Row row;
    row.key = {pair.a, pair.b, p.id, pair.partA, pair.partB};
    // Общая точка приложения — середина между точками на двух поверхностях.
    row.point = Real(0.5) * (p.onA + p.onB);
    row.normal = pair.manifold.normal;
    row.separation = p.separation;
    row.restitution = std::max(a.restitution, b.restitution);
    row.normalMass = ContactRows::effectiveMass(a, b, row.point, row.normal);
    row.touching = pair.inContact() && p.separation <= kContactDistance;
    row.startSpeed = row.normal.dot(pointVelocity(b, row.point) - pointVelocity(a, row.point));
    row.roundA = pair.manifold.roundA;
    row.roundB = pair.manifold.roundB;
    row.faceOnB = pair.manifold.faceOnB;
    return row;
}

} // namespace

ContactSolver::ContactSolver(std::vector<Body>& bodies, const std::vector<ContactPair>& pairs, Vector3 up,
                             Real restBounceSpeed, const ContactForces* pressure, const JointSet* joints)
    : m_state(bodies, pressure, up, restBounceSpeed, joints),
      m_friction(m_state),
      m_assembly(m_state),
      m_coupled(m_state, m_friction),
      m_slides(m_state, m_friction),
      m_warm(m_state, m_friction) {
    for (const ContactPair* each : bottomUp(pairs, up)) {
        const ContactPair& pair = *each;
        const Body& a = m_state.bodies[pair.a];
        const Body& b = m_state.bodies[pair.b];
        const size_t first = m_state.rows.size();
        for (int i = 0; i < pair.manifold.count; ++i)
            m_state.rows.push_back(rowOf(pair, pair.manifold.points[i], a, b));
        m_state.pairs.push_back(m_friction.frictionOf(pair, first, m_state.rows.size()));
    }
    if (m_state.joints)
        for (const Joint& joint : *m_state.joints)
            for (const Bond& bond : joint.bonds(m_state.bodies, m_state.bodies)) m_state.bonds.push_back(bond);
    m_state.bondImpulse.assign(m_state.bonds.size(), 0);
    m_state.bondGoal.assign(m_state.bonds.size(), 0);
    for (const Bond& bond : m_state.bonds) m_state.bondStart.push_back(m_state.speed(ContactRows::bondLine(bond)));
    m_state.setDrift(m_state.bodies);
}

void ContactSolver::bondImpulses(StepArray<Vector3>& linear, StepArray<Vector3>& angular) const {
    linear.assign(m_state.bodies.size(), {});
    angular.assign(m_state.bodies.size(), {});
    for (size_t j = 0; j < m_state.bonds.size(); ++j) {
        const Bond& bond = m_state.bonds[j];
        if (bond.driven || bond.soft) continue;
        if (!m_state.bodies[bond.b].hasInfiniteMass()) {
            linear[bond.b] += m_state.bondImpulse[j] * bond.linear;
            angular[bond.b] += m_state.bondImpulse[j] * bond.angularB;
        }
        if (!m_state.bodies[bond.a].hasInfiniteMass()) {
            linear[bond.a] += -m_state.bondImpulse[j] * bond.linear;
            angular[bond.a] += -m_state.bondImpulse[j] * bond.angularA;
        }
    }
}

void ContactSolver::solve(const StepArray<Real>& goal) {
    const System s = m_assembly.assemble(goal);
    // Скользящие и сорвавшиеся пары обходятся по очереди после точного решения остальных. Круги
    // повторяются, пока условия задачи не выполнены с допуском (residual) — или пока поправки не
    // перестанут убывать: при больших отношениях масс округление не даёт им опуститься ниже
    // своего уровня, и дальше круги ничего не меняют.
    //
    // Мерка сходимости — невязка скорости, а не изменение импульсов. В вырожденной задаче импульсы
    // могут меняться от круга к кругу, не меняя скоростей: у пирамиды из 36 кубов круги шли до
    // правила «не убывают» при скоростях, выполненных с первого круга, а импульс ненагруженной
    // точки рос на одну и ту же величину каждый круг.
    //
    // В той же вырожденной задаче цели лишних точек расходятся на допуск прошлого
    // решения, добавка kProximal делит его на себя, и силы ползут с каждым кругом.
    // Поэтому центр добавки едет за силами, только пока поправка убывает.
    FrictionMixing mixing(m_state, m_friction, s);
    StepArray<Real> centre;
    Real best = std::numeric_limits<Real>::infinity();
    int stalled = 0;
    for (m_state.iterations = 1; m_state.iterations <= kMaxIterations; ++m_state.iterations) {
        Real worst = m_coupled.solveTogether(s, goal, centre);
        mixing.start();
        const Real rubbing = m_friction.solveSliding(s, goal);
        if (rubbing < kSolved && m_coupled.residual(s, goal) < kSolved) return;
        worst = std::max(worst, rubbing);
        if (worst < kSolved) return;
        if (worst < best / 2) {
            best = worst;
            stalled = 0;
            centre.clear();
        } else if (++stalled == kMaxStalled)
            break;
        mixing.mix(worst);
    }
    mixing.restoreBest();
    stopApproach(s, goal);
}

// Чередование не сошлось, а последним был обход трения: он мог оставить точки сближающимися.
// Нормали решаются ещё раз — невыполненным остаётся закон трения, а не непроникание. Одно
// решение оставляет невязку от добавки kProximal (10⁻⁶ от поправки), повторное её убирает.
void ContactSolver::stopApproach(const System& s, const StepArray<Real>& goal) {
    constexpr int kMaxPasses = 4;
    StepArray<Real> centre;
    for (int pass = 0; pass < kMaxPasses; ++pass) {
        centre.clear();
        if (m_coupled.solveTogether(s, goal, centre) < kSolved) return;
    }
}

void ContactSolver::solveImpacts() {
    // Отскок определяется скоростью, с которой тела пришли, поэтому цели считаются до решения.
    StepArray<Real> goal(m_state.rows.size(), kIdle);
    for (size_t i = 0; i < m_state.rows.size(); ++i) {
        if (!m_state.rows[i].touching) continue;
        // Отскок, который не вывел бы тело из полосы касания, — не отскок: иначе тело,
        // приходящее в покой, отскакивало бы бесконечно много раз за конечное время.
        const Real approach = m_state.rows[i].startSpeed;
        goal[i] = approach < -m_state.restBounceSpeed ? -m_state.rows[i].restitution * approach : Real(0);
    }
    reset();
    m_state.holding = false;
    m_state.holdTime = 0;
    // Скорость вдоль запертой свободы — нулевая, вдоль свободы с приводом — заданная.
    for (size_t j = 0; j < m_state.bonds.size(); ++j) m_state.bondGoal[j] = m_state.bonds[j].speed;
    solve(goal);
}

ContactForces ContactSolver::pressures() const {
    ContactForces known;
    for (size_t i = 0; i < m_state.rows.size(); ++i)
        if (m_state.rows[i].touching) known[m_state.rows[i].key] = {m_state.sum[i], {}, 0};
    known.order();
    return known;
}

void ContactSolver::reset() {
    m_state.sum.assign(m_state.rows.size(), 0);
    for (Pair& pair : m_state.pairs) pair.impulse = {};
    std::fill(m_state.bondImpulse.begin(), m_state.bondImpulse.end(), Real(0));
}

void ContactSolver::solveOverlap() {
    StepArray<Real> goal(m_state.rows.size(), kIdle);
    for (size_t i = 0; i < m_state.rows.size(); ++i)
        if (m_state.rows[i].touching)
            goal[i] = m_state.rows[i].separation < -kOverlap / 2 ? -m_state.rows[i].separation : Real(0);
    reset();
    m_state.holding = false;
    // Разошедшаяся связь за единицу времени возвращается на место; пройденный предел хода — тоже,
    // а не пройденный не даёт к себе подойти ближе, чем осталось.
    for (size_t j = 0; j < m_state.bonds.size(); ++j)
        m_state.bondGoal[j] = m_state.bonds[j].oneSided ? -m_state.bonds[j].gap : -m_state.bonds[j].error;
    solve(goal);
}

ContactForces ContactSolver::solveRestingContacts(Real h, const ContactForces& previous) {
    StepArray<Real> goal(m_state.rows.size(), kIdle);
    for (size_t i = 0; i < m_state.rows.size(); ++i) {
        if (m_state.rows[i].touching) goal[i] = -m_state.rows[i].startSpeed - h * m_state.rows[i].drift;
    }
    reset();
    m_state.holding = true;
    m_state.holdTime = h;
    // Связь за отрезок не должна разойтись: как и у точки контакта, перемещение равно средней из
    // скоростей в начале и в конце, умноженной на h, плюс уход от вращения тел.
    for (size_t j = 0; j < m_state.bonds.size(); ++j) {
        const Bond& bond = m_state.bonds[j];
        m_state.bondGoal[j] = bond.soft
                                  ? -h * bond.stiffness * bond.stretch / (h * h * bond.stiffness + h * bond.damping)
                              : bond.driven ? bond.speed
                                            : -m_state.bondStart[j] - h * bond.drift +
                                                  (j < m_state.bondBias.size() ? m_state.bondBias[j] : Real(0));
    }
    m_warm.apply(goal, previous, h);
    solve(goal);

    // Сила трения пары запоминается поровну на её касающихся точках: при тёплом старте доли
    // складываются обратно.
    ContactForces forces;
    for (const Pair& pair : m_state.pairs) {
        int touching = 0;
        for (size_t i = pair.first; i < pair.last; ++i) touching += m_state.rows[i].touching;
        const Real share = touching ? 1 / (h * touching) : Real(0);
        for (size_t i = pair.first; i < pair.last; ++i)
            if (m_state.rows[i].touching)
                forces[m_state.rows[i].key] = {
                    m_state.sum[i] / h, share * (pair.impulse[0] * pair.tangent1 + pair.impulse[1] * pair.tangent2),
                    share * pair.impulse[2]};
    }
    forces.order();
    return forces;
}

} // namespace kp
