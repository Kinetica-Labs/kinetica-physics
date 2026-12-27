#include "ExactStep.hpp"

#include "BondShake.hpp"
#include "ContactLever.hpp"
#include "EdgeLine.hpp"
#include "OverlapSeparation.hpp"
#include "collision/PairFinder.hpp"
#include "memory/StepMemory.hpp"

#include <algorithm>

namespace kp {
namespace {

// Сколько раз отрезок укорачивается до ближайшего события — удара или остановки скольжения.
constexpr int kMaxRefinements = 8;

// На сколько радиан тело, которое чего-то касается, может повернуться за один отрезок.
//
// Силы контакта на отрезке постоянны и найдены по геометрии его начала; для тела, успевшего провернуться, они теряют
// смысл. Тело, которое перекатывается через ребро, при пределе 1 получает за отрезок до 10 % лишней энергии, при
// 0,25 — не больше 2 %.
constexpr Real kMaxContactTurn = Real(0.25);

// Поправка скорости от вращения тел, ниже которой второй проход расчёта сил не нужен, м/с.
constexpr Real kDriftResolved = Real(1e-10);

// м/с: медленнее тело стоит, и за кадр в 1/60 с кривизна радиуса 1 см сдвинет зазор на 10⁻¹² м
constexpr Real kStanding = Real(1e-5);

bool unchanged(const Body& x, const Body& y) {
    const auto same = [](Vector3 p, Vector3 q) { return p.x == q.x && p.y == q.y && p.z == q.z; };
    return same(x.position, y.position) && same(x.linearMomentum, y.linearMomentum) &&
           same(x.angularMomentum, y.angularMomentum) && x.orientation.w == y.orientation.w &&
           x.orientation.x == y.orientation.x && x.orientation.y == y.orientation.y &&
           x.orientation.z == y.orientation.z;
}

} // namespace

void ExactStep::run(Real dt) {
    m_shortestFit = dt / 64;
    int idle = 0; // сколько отрезков подряд не продвинули время и не изменили тела
    for (Real remaining = dt; remaining > 0 && !m_report.stalled; ++m_report.segments) {
        if (maxSegments > 0 && m_report.segments == maxSegments) {
            m_report.unfinished = remaining;
            break;
        }
        const std::vector<Body> before = m_bodies;
        const Real passed = advance(remaining);
        remaining -= passed;
        idle = passed == 0 && std::equal(m_bodies.begin(), m_bodies.end(), before.begin(), unchanged) ? idle + 1 : 0;
        m_report.stalled = idle == 2;
    }
    // Вторую половину толчка связей даёт удар в начале следующего отрезка (см. move); чтобы
    // и в конце шага скорости тел не шли вдоль связей, он решается здесь.
    if (!m_joints.empty()) resolveImpacts(contacts(0));
}

std::vector<ContactPair> ExactStep::contacts(Real h) const {
    std::vector<ContactPair> pairs = PairFinder(m_bodies, m_gravity).pairs(h, m_joints);
    spanEdgeLines(pairs, m_bodies);
    addDeepestPoints(pairs, m_bodies);
    return pairs;
}

// Укорачивает отрезок, пока тело в контакте поворачивается на нём больше предела.
//
// Делить длину на «во сколько раз превышен предел» нельзя: силы, найденные на длинный отрезок для быстро вращающегося
// тела, огромны, поворот от них растёт куда быстрее времени, и отрезок сразу стал бы ничтожным. А при нынешней угловой
// скорости ω телу хватило бы времени предел / ω. Поэтому короче его половины отрезок за один раз не делается.
void ExactStep::limitTurn(const std::vector<ContactPair>& pairs, Real& time, Forces& forces, Cut& cut) {
    for (Real turn; (turn = m_events.contactTurn(pairs, forces.rates, time)) > kMaxContactTurn;) {
        // поворот без сил
        const Real atPresentSpin = m_events.contactTurn(pairs, StepArray<Rate>(m_bodies.size()), time);
        const Real unforced = atPresentSpin > 0 ? time * kMaxContactTurn / atPresentSpin : time;
        time = std::max(time * std::min(Real(0.5), kMaxContactTurn / turn), std::min(time, unforced) / 2);
        forces = forcesWithin(pairs, time);
        cut = Cut::Turn;
    }
}

// Укорачивает отрезок до ближайшего события — удара или остановки скольжения.
//
// Силы найдены так, чтобы точки контакта не сместились за всё h. Приложенные лишь на часть этого времени, они совершили
// бы работу и добавили телам энергию. Поэтому вместе с длиной отрезка пересчитываются и силы — пока внутри не останется
// событий.
//
// Два крайних случая. Остановка скольжения, до которой на часах отрезка не дойти (h − t = h), считается уже
// наступившей. Удар — жёсткая граница: дальше него отрезок не идёт никогда, даже если выходит нулевым.
void ExactStep::cutAtEvents(const std::vector<ContactPair>& pairs, Real h, Real& time, Forces& forces, Cut& cut,
                            ContactSolver::SlidingStop& stopped) {
    bool verified = false; // при нынешних силах на отрезке нет событий
    for (int refinement = 0; refinement < kMaxRefinements && time > 0 && !verified; ++refinement) {
        const Real impact = std::min(m_events.earliestImpact(pairs, forces.rates, time),
                                     m_events.earliestLimit(forces.rates, time));
        const bool slides = forces.slidingStop.time <= impact && h - forces.slidingStop.time != h;
        const Real event = slides ? forces.slidingStop.time : impact;
        verified = event >= time;
        if (verified) break;
        stopped = slides ? forces.slidingStop : ContactSolver::SlidingStop{};
        cut = slides ? Cut::SlidingStop : Cut::Impact;
        time = event;
        if (time > 0) forces = forcesWithin(pairs, time);
    }
    // Силы, найденные последними, на удары ещё не проверены: укорачивания кончились раньше.
    if (!verified && time > 0) {
        const Real impact = std::min(m_events.earliestImpact(pairs, forces.rates, time),
                                     m_events.earliestLimit(forces.rates, time));
        if (impact < time) {
            time = impact;
            cut = Cut::Impact;
        }
    }
}

// Движение тел на отрезке при постоянных силах: половина толчка, полёт, вторая половина (bodyAfter).
//
// Почему сила связи сочленения входит только в первую половину толчка. Она направлена так, как связь стояла в начале
// отрезка. К концу тело повернулось, и та же сила уже не перпендикулярна связи: её вторая половина толкала бы тело
// вдоль разрешённого движения и раскачивала маятник. Поэтому первая половина решает, куда тело придёт, а вторую даёт
// связь в новом положении: следующий отрезок начинается с удара, который обнуляет скорость вдоль связей. Вместе это
// схема RATTLE: она симметрична во времени, и энергия в ней не растёт. Andersen, «Rattle: a "velocity" version of the
// Shake algorithm for molecular dynamics calculations», J. Comput. Phys. 52, 1983.
//
// Почему у второй половины свои плечи (leverRates). Силы опоры и трения приложены к двум телам в общей точке, а за
// отрезок она уходит. Со старыми плечами пара сил ±F меняла бы момент импульса системы, и шар, катящийся через кромку,
// набирал бы энергию из ничего.
void ExactStep::move(const std::vector<ContactPair>& pairs, const Forces& forces, Real time) {
    StepArray<Transform> start(m_bodies.size());
    for (size_t i = 0; i < m_bodies.size(); ++i) {
        Body& body = m_bodies[i];
        start[i] = body.pose();
        AirFlight flight;
        if (m_isFlying[i]) flight = flyThroughAir(body, pullOn(body), time);
        integrateMomentum(body, forces.rates[i].force, forces.rates[i].torque, time / 2);
        integratePose(body, time);
        if (m_isFlying[i]) body.position = start[i].position + flight.shift;
    }
    const StepArray<Rate> lever = leverRates(m_bodies, start, pairs, m_contactForces);
    for (size_t i = 0; i < m_bodies.size(); ++i) {
        integrateMomentum(m_bodies[i], forces.rates[i].force - forces.bonds[i].force + lever[i].force,
                          forces.rates[i].torque - forces.bonds[i].torque + lever[i].torque, time / 2);
        // Сопротивление среды за пройденное время (Body::linearDamping): p ← p / (1 + t c).
        m_bodies[i].linearMomentum = (1 / (1 + time * m_bodies[i].linearDamping)) * m_bodies[i].linearMomentum;
        m_bodies[i].angularMomentum = (1 / (1 + time * m_bodies[i].angularDamping)) * m_bodies[i].angularMomentum;
    }
}

void ExactStep::findFlying(const std::vector<ContactPair>& pairs) {
    m_isFlying.assign(m_bodies.size(), 0);
    for (size_t i = 0; i < m_bodies.size(); ++i)
        m_isFlying[i] = m_bodies[i].airDrag > 0 && !m_bodies[i].hasInfiniteMass();
    for (const ContactPair& pair : pairs)
        if (pair.inContact()) m_isFlying[size_t(pair.a)] = m_isFlying[size_t(pair.b)] = 0;
    for (const Joint& joint : m_joints) m_isFlying[size_t(joint.a)] = m_isFlying[size_t(joint.b)] = 0;
}

// Один отрезок шага длиной не больше h; возвращает, сколько времени пройдено.
Real ExactStep::advance(Real h) {
    std::vector<ContactPair> touching = contacts(0);
    if (OverlapSeparation(m_bodies, m_joints, up()).separate(touching)) touching = contacts(0);
    notify(StepStage::Separation);
    resolveImpacts(touching);
    notify(StepStage::Impact);

    std::vector<ContactPair> pairs = contacts(h);
    findFlying(pairs);
    Real time = h;
    Forces forces = forcesWithin(pairs, time);
    Cut cut = Cut::None;
    limitTurn(pairs, time, forces, cut);
    ContactSolver::SlidingStop stopped;
    cutAtEvents(pairs, h, time, forces, cut, stopped);
    // после событий: дальше них GJK видит ребро, до которого тела не долетят
    if (time > 0 && forces.moving && m_joints.empty()) {
        const Real found = time;
        const bool changed = fitGaps(pairs, time, forces);
        if (time < found) cut = Cut::Turn;
        if (changed) cutAtEvents(pairs, h, time, forces, cut, stopped);
    }
    m_report.impacts += cut == Cut::Impact;
    m_report.slidingStops += cut == Cut::SlidingStop;
    m_report.turnLimits += cut == Cut::Turn;
    if (cut == Cut::SlidingStop) m_stoppedThisStep.push_back({stopped.a, stopped.b});
    m_stopped = stopped;
    notify(StepStage::Forces);
    move(pairs, forces, time);
    lastPairs = std::move(pairs);
    notify(StepStage::Motion);
    return time;
}

// Удары: тела, которые уже касаются и сближаются, мгновенно меняют скорости. Внешние силы в этом
// не участвуют — за нулевое время они ничего не успевают.
void ExactStep::resolveImpacts(const std::vector<ContactPair>& touching) {
    const auto strike = [&](const ContactForces& pressing) {
        ContactSolver solver(m_bodies, touching, up(), restBounceSpeed(), &pressing, &m_joints);
        solver.solveImpacts();
        m_report.solverIterations = std::max(m_report.solverIterations, solver.iterations());
        return solver.pressures();
    };

    // Первый проход находит, на какие точки пришёлся удар, второй прикладывает трение в центре этих точек.
    const std::vector<Body> before = m_bodies;
    const ContactForces struck = strike(m_contactForces);
    if (std::none_of(struck.begin(), struck.end(), [](const auto& entry) { return entry.second.normal > 0; })) return;
    if (onStrike) onStrike(touching, struck, before);
    m_bodies = before;
    strike(struck);
}

// Силы на отрезке h: тяжесть и реакции опоры. Они находятся как изменение импульсов за весь
// отрезок и возвращаются скоростью этого изменения; сами импульсы остаются прежними. Так
// отрезок можно оборвать в момент удара, приложив ровно ту долю сил, которая успела подействовать.
//
// Первый проход находит силы по скоростям начала отрезка. Дальше они уточняются:
//  — если тела вращаются: ускорения точек касания без сил берутся по импульсам середины
//    отрезка, которые дал первый проход (forcesPass);
//  — если есть сочленения: связь подбирается так, чтобы быть выполненной в конце отрезка точно
//    (BondShake).
ExactStep::Forces ExactStep::computeForces(const std::vector<ContactPair>& pairs, Real h) {
    const std::vector<Body> before = m_bodies;
    Forces forces{StepArray<Rate>(m_bodies.size()), {h}, StepArray<Rate>(m_bodies.size())};
    BondShake shake(m_joints, before, h);
    bool again = true;
    for (int pass = 0; again; ++pass) {
        again = forcesPass(pairs, h, pass, before, shake.bias(), forces);
        if (m_joints.empty()) continue;

        const BondShake::Verdict verdict = shake.judge(forces.rates);
        forces.resolved = verdict == BondShake::Verdict::Found;
        if (verdict == BondShake::Verdict::TooLong) break;
        again = again || verdict == BondShake::Verdict::Again;
    }
    return forces;
}

// Один проход решателя. true — тела вращаются заметно, и силы нужно уточнить по импульсам середины.
bool ExactStep::forcesPass(const std::vector<ContactPair>& pairs, Real h, int pass, const std::vector<Body>& before,
                           const StepArray<Real>& bias, Forces& forces) {
    // запоминает скорости до толчка
    ContactSolver solver(m_bodies, pairs, up(), restBounceSpeed(), &m_contactForces, &m_joints);
    solver.settle(m_stopped);
    if (pass > 0) solver.setDrift(middleOf(before, forces.rates, h));
    solver.biasBonds(bias);
    solveForces(solver, h, before, forces);
    if (pass > 0) return false;
    const std::vector<Body> middle = middleOf(before, forces.rates, h);
    const bool turning = solver.setDrift(middle) * h >= kDriftResolved;
    forces.moving = turning || std::any_of(middle.begin(), middle.end(),
                                           [](const Body& body) { return body.linearVelocity().length() > kStanding; });
    return turning;
}

// Силы — изменение импульсов за отрезок, делённое на h; тела возвращаются к началу отрезка.
void ExactStep::solveForces(ContactSolver& solver, Real h, const std::vector<Body>& before, Forces& forces) {
    for (size_t i = 0; i < m_bodies.size(); ++i) {
        Body& body = m_bodies[i];
        if (body.hasInfiniteMass()) continue;
        // Воздух входит средней за отрезок силой. Стоящему телу он не мешает: скорость ноль, и сила ноль.
        Vector3 air;
        if (body.airDrag > 0)
            air = m_isFlying[i] ? flyThroughAir(body, pullOn(body), h).gain - h * pullOn(body)
                                : slowedByAir(body, body.linearVelocity(), h);
        const Vector3 weight = (1 / body.mass.inverseMass) * m_gravity;
        if (isForced(body))
            integrateMomentum(body, weight + body.force, body.torque, h);
        else
            integrateMomentum(body, weight, {}, h);
        if (body.airDrag > 0) body.linearMomentum += (1 / body.mass.inverseMass) * air;
    }
    for (const Joint& joint : m_joints) joint.applyDrive(m_bodies, h);
    m_contactForces = solver.solveRestingContacts(h, m_contactForces);
    forces.slidingStop = solver.slidingStop(h, m_stoppedThisStep);
    m_report.solverIterations = std::max(m_report.solverIterations, solver.iterations());
    StepArray<Vector3> bondLinear, bondAngular;
    solver.bondImpulses(bondLinear, bondAngular);
    for (size_t i = 0; i < m_bodies.size(); ++i) {
        forces.rates[i] = {(1 / h) * (m_bodies[i].linearMomentum - before[i].linearMomentum),
                           (1 / h) * (m_bodies[i].angularMomentum - before[i].angularMomentum)};
        forces.bonds[i] = {(1 / h) * bondLinear[i], (1 / h) * bondAngular[i]};
        m_bodies[i] = before[i];
    }
}

// Уточняет силы опоры по зазору, измеренному там, куда они приводят тела (GapDrift.hpp).
// Подбор не сошёлся — отрезок делится пополам. false — силы и так верны.
bool ExactStep::fitGaps(const std::vector<ContactPair>& pairs, Real& time, Forces& forces) {
    if (std::none_of(pairs.begin(), pairs.end(), [&](const ContactPair& pair) { return hasCurvedGap(pair, m_bodies); }))
        return false;
    const std::vector<Body> before = m_bodies;
    bool changed = false;
    for (;; time /= 2, forces = computeForces(pairs, time), changed = true) {
        GapFit fit;
        GapFit::Verdict verdict = GapFit::Verdict::Again;
        while (verdict == GapFit::Verdict::Again &&
               m_events.contactTurn(pairs, forces.rates, time) <= kMaxContactTurn) {
            ContactSolver solver(m_bodies, pairs, up(), restBounceSpeed(), &m_contactForces, &m_joints);
            solver.settle(m_stopped);
            const std::vector<Body> middle = middleOf(before, forces.rates, time);
            solver.setDrift(middle);
            verdict = fit.judge(solver.measureDrift(middle, endOf(before, forces.rates, time), m_contactForces, time));
            if (verdict == GapFit::Verdict::Again) {
                solveForces(solver, time, before, forces);
                changed = true;
            }
        }
        if (verdict != GapFit::Verdict::TooLong || time <= m_shortestFit) return changed;
    }
}

// Силы на отрезке не длиннее time. Если связи сочленений на таком отрезке не сошлись, отрезок
// делится пополам: на коротком отрезке тела поворачиваются меньше, и подбор сходится.
ExactStep::Forces ExactStep::forcesWithin(const std::vector<ContactPair>& pairs, Real& time) {
    for (;; time /= 2) {
        Forces forces = computeForces(pairs, time);
        if (forces.resolved || time + time / 2 == time) return forces;
    }
}

// Единичный вектор против силы тяжести; нулевой, если тяжести нет.
Vector3 ExactStep::up() const {
    const Real g = m_gravity.length();
    return g > 0 ? (-1 / g) * m_gravity : Vector3{};
}

// Скорость, с которой тело под действием тяжести поднялось бы ровно на ширину полосы касания:
// v² = 2 g s. Удар слабее этого считается приходом в покой.
Real ExactStep::restBounceSpeed() const { return sqrt(2 * m_gravity.length() * kContactDistance); }

} // namespace kp
