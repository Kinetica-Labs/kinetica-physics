#include <math/StepMemory.h>
#include "ExactStep.h"

#include <collision/PairFinder.h>
#include <dynamics/Integrator.h>
#include "ContactLever.h"
#include "EdgeLine.h"
#include "OverlapSeparation.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace kp {
namespace {

// Сколько раз отрезок укорачивается до ближайшего события — удара или остановки скольжения.
constexpr int kMaxRefinements = 8;

// На сколько радиан тело, которое чего-то касается, может повернуться за один отрезок. Силы контакта на
// отрезке постоянны и найдены по геометрии его начала; для тела, успевающего провернуться, они теряют
// смысл. Стержень, после удара на 10 км/с вращающийся со скоростью 10⁵ рад/с, получал на отрезке в 1/60
// с «угловую скорость» 3·10¹¹ рад/с. При пределе 1 тело, которое перекатывается через ребро, за отрезок
// получало лишнего до 10 % энергии; при 0,25 — не больше 2 %.
constexpr Real kMaxContactTurn = Real(0.25);

// Поправка скорости от вращения тел, ниже которой второй проход расчёта сил не нужен, м/с.
constexpr Real kDriftResolved = Real(1e-10);

// м/с: медленнее тело стоит, и за кадр в 1/60 с кривизна радиуса 1 см сдвинет зазор на 10⁻¹² м
constexpr Real kStanding = Real(1e-5);

// Нарушение связи сочленения в конце отрезка, ниже которого силы считаются найденными: метры и
// радианы. И сколько раз силы уточняются ради этого.
constexpr Real kBondResolved = Real(1e-11);
constexpr int kMaxBondPasses = 12;

bool unchanged(const Body& x, const Body& y) {
    const auto same = [](Vector3 p, Vector3 q) { return p.x == q.x && p.y == q.y && p.z == q.z; };
    return same(x.position, y.position) && same(x.linearMomentum, y.linearMomentum) &&
           same(x.angularMomentum, y.angularMomentum) && x.orientation.w == y.orientation.w &&
           x.orientation.x == y.orientation.x && x.orientation.y == y.orientation.y &&
           x.orientation.z == y.orientation.z;
}

// Тела с импульсами середины отрезка h при силах rates.
std::vector<Body> middleOf(std::vector<Body> bodies, const StepArray<Rate>& rates, Real h) {
    for (size_t i = 0; i < bodies.size(); ++i) {
        bodies[i].linearMomentum += (h / 2) * rates[i].force;
        bodies[i].angularMomentum += (h / 2) * rates[i].torque;
    }
    return bodies;
}

// Те же тела в его конце.
std::vector<Body> endOf(std::vector<Body> bodies, const StepArray<Rate>& rates, Real h) {
    for (size_t i = 0; i < bodies.size(); ++i) bodies[i] = advanced(bodies[i], rates[i].force, rates[i].torque, h);
    return bodies;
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
    // Вторую половину толчка связей даёт удар в начале следующего отрезка (см. advanced); чтобы
    // и в конце шага скорости тел не шли вдоль связей, он решается здесь.
    if (!m_joints.empty()) resolveImpacts(contacts(0));
}

std::vector<ContactPair> ExactStep::contacts(Real h) const {
    std::vector<ContactPair> pairs = PairFinder(m_bodies, m_gravity).pairs(h, m_joints);
    spanEdgeLines(pairs, m_bodies);
    addDeepestPoints(pairs, m_bodies);
    return pairs;
}

// Отрезок укорачивается, пока тело в контакте поворачивается на нём больше предела. Силы,
// найденные на длинный отрезок для быстро вращающегося тела, огромны, и поворот от них растёт
// куда быстрее времени: деление длины на «во сколько раз превышен предел» бросало отрезок с
// 1/60 с сразу на пикосекунды, хотя при нынешней угловой скорости ω телу хватило бы предел / ω.
// Поэтому короче половины этого времени отрезок за один раз не делается.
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

// Событие — удар или остановка скольжения — обрывает отрезок раньше, чем кончается h. Силы
// найдены так, чтобы точки контакта не сместились за всё h; приложенные лишь на часть этого
// времени, они совершают работу и добавляют телам энергию. Поэтому отрезок укорачивается до
// события, а силы пересчитываются на новую длину — пока внутри отрезка событий не останется.
// Остановка скольжения, до которой на часах отрезка не дойти (h − t = h), считается уже
// наступившей и событием не является. Удар — жёсткая граница: отрезок не идёт дальше него
// никогда, даже если удар наступает сразу и отрезок выходит нулевым.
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

// Движение тел на отрезке при постоянных силах: половина толчка, полёт, вторая половина (advanced).
//
// Сила связи сочленения направлена так, как связь стояла в начале отрезка;
// в конце отрезка тело повёрнуто, и та же сила уже не перпендикулярна связи — её вторая половина
// толкала бы тело вдоль разрешённого движения и накачивала энергию (маятник за 20 с набирал
// полторы своей энергии). Поэтому сила связи участвует только в первой половине толчка — от неё
// зависит, куда тело придёт, — а вторую половину даёт связь в новом положении: следующий отрезок
// начинается с удара, который обнуляет скорость вдоль связей. Вместе это схема RATTLE: она
// симметрична во времени, и энергия в ней не растёт. Andersen, «Rattle: a "velocity" version of
// the Shake algorithm for molecular dynamics calculations», J. Comput. Phys. 52, 1983.
//
// Силы опоры и трения пары приложены к двум телам в общей точке, и за отрезок она уходит: плечи второй
// половины толчка — по новому её месту (leverRates). Без этого пара сил ±F меняла момент импульса системы
// (куча без тяжести — 5·10⁻⁶ за 5 с), а шар, катящийся через кромку, набирал до 0,65 своего m g R.
void ExactStep::move(const std::vector<ContactPair>& pairs, const Forces& forces, Real time) {
    StepArray<Transform> start(m_bodies.size());
    for (size_t i = 0; i < m_bodies.size(); ++i) {
        start[i] = m_bodies[i].pose();
        integrateVelocity(m_bodies[i], forces.rates[i].force, forces.rates[i].torque, time / 2);
        integratePosition(m_bodies[i], time);
    }
    const StepArray<Rate> lever = leverRates(m_bodies, start, pairs, m_contactForces);
    for (size_t i = 0; i < m_bodies.size(); ++i) {
        integrateVelocity(m_bodies[i], forces.rates[i].force - forces.bonds[i].force + lever[i].force,
                          forces.rates[i].torque - forces.bonds[i].torque + lever[i].torque, time / 2);
        // Сопротивление среды за пройденное время (Body::linearDamping): p ← p / (1 + t c).
        m_bodies[i].linearMomentum = (1 / (1 + time * m_bodies[i].linearDamping)) * m_bodies[i].linearMomentum;
        m_bodies[i].angularMomentum = (1 / (1 + time * m_bodies[i].angularDamping)) * m_bodies[i].angularMomentum;
    }
}

// Один отрезок шага длиной не больше h; возвращает, сколько времени пройдено.
Real ExactStep::advance(Real h) {
    std::vector<ContactPair> touching = contacts(0);
    if (OverlapSeparation(m_bodies, m_joints, up()).separate(touching)) touching = contacts(0);
    notify(StepStage::Separation);
    resolveImpacts(touching);
    notify(StepStage::Impact);

    const std::vector<ContactPair> pairs = contacts(h);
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
    notify(StepStage::Motion);
    return time;
}

// Удары: тела, которые уже касаются и сближаются, мгновенно меняют скорости. Внешние силы в этом
// не участвуют — за нулевое время они ничего не успевают.
void ExactStep::resolveImpacts(const std::vector<ContactPair>& touching) {
    // Два прохода: первый находит, на какие точки пришёлся удар, второй прикладывает трение в
    // центре этих точек. Если удара не было, второй проход не нужен.
    const std::vector<Body> before = m_bodies;
    ContactSolver first(m_bodies, touching, up(), restBounceSpeed(), &m_contactForces, &m_joints);
    first.solveImpacts();
    m_report.solverIterations = std::max(m_report.solverIterations, first.iterations());
    const ContactForces struck = first.pressures();
    bool any = false;
    for (const auto& [id, impulse] : struck) any = any || impulse.normal > 0;
    if (!any) return;
    m_bodies = before;
    ContactSolver solver(m_bodies, touching, up(), restBounceSpeed(), &struck, &m_joints);
    solver.solveImpacts();
    m_report.solverIterations = std::max(m_report.solverIterations, solver.iterations());
}

// Силы на отрезке h: тяжесть и реакции опоры. Они находятся как изменение импульсов за весь
// отрезок и возвращаются скоростью этого изменения; сами импульсы остаются прежними. Так
// отрезок можно оборвать в момент удара, приложив ровно ту долю сил, которая успела подействовать.
//
// Первый проход находит силы по скоростям начала отрезка. Дальше они уточняются:
//  — если тела вращаются: ускорения точек касания без сил берутся по импульсам середины
//    отрезка, которые дал первый проход (forcesPass);
//  — если есть сочленения: связь подбирается так, чтобы быть выполненной в конце отрезка точно
//    (shakeBonds).
ExactStep::Forces ExactStep::computeForces(const std::vector<ContactPair>& pairs, Real h) {
    const std::vector<Body> before = m_bodies;
    Forces forces{StepArray<Rate>(m_bodies.size()), {h}, StepArray<Rate>(m_bodies.size())};
    BondShake shake;
    for (int pass = 0;; ++pass) {
        bool again = forcesPass(pairs, h, pass, before, shake.bias, forces);
        if (!m_joints.empty()) {
            if (!shakeBonds(shake, before, forces, pass, h)) break;
            again = again || !forces.resolved;
        }
        if (!again) break;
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
    for (Body& body : m_bodies) {
        if (body.isStatic()) continue;
        const Vector3 weight = (1 / body.mass.inverseMass) * m_gravity;
        if (isForced(body))
            integrateVelocity(body, weight + body.force, body.torque, h);
        else
            integrateVelocity(body, weight, {}, h);
    }
    for (const Joint& joint : m_joints) joint.applyDrive(m_bodies, h);
    m_contactForces = solver.solveRestingContacts(h, m_contactForces, shockPropagation);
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

// Уточняет силы опоры по зазору, измеренному там, куда они приводят тела (GapDrift.h).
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

// Поправка связей — малая добавка к движению без неё: нарушение C в конце отрезка второго порядка
// по повороту тел. Если она меняет поворот тела за отрезок больше чем на kMaxTurn, подбор разошёлся
// (тяжёлый груз на лёгкой цепи): касательная поправка «−2 C / h» отклик уже не описывает, а честно
// интегрировать такое пробное состояние — миллионы частей поворота (integratePosition). true —
// отрезок слишком длинен; проход 0 идёт без поправки и запоминается как точка отсчёта.
bool ExactStep::shakeDiverged(BondShake& shake, const std::vector<Body>& before, const Forces& forces, int pass,
                              Real h) {
    const std::vector<Body> middle = middleOf(before, forces.rates, h);
    if (pass == 0) shake.spin.clear();
    bool diverged = false;
    for (size_t i = 0; i < middle.size(); ++i) {
        const Vector3 spin = middle[i].angularVelocity();
        if (pass == 0)
            shake.spin.push_back(spin);
        else
            diverged = diverged || (spin - shake.spin[i]).length() * h > kMaxTurn;
    }
    return diverged;
}

// Сила связи постоянна на отрезке и направлена как в его начале, а тела за отрезок
// поворачиваются, и связь, выполненная «по касательной», в конце отрезка расходится. Поэтому
// нарушение C в конце отрезка гасится поправкой −2 C / h к конечной скорости вдоль связи
// (перемещение при постоянной силе — средняя скорость на h). Это схема SHAKE: она симметрична во
// времени и, в отличие от сдвига тел на место без изменения скоростей, не накачивает энергию.
// Ryckaert, Ciccotti, Berendsen, «Numerical integration of the Cartesian equations of motion of a
// system with constraints», J. Comput. Phys. 23, 1977. false — подбор не сходится, отрезок
// слишком длинен (его укоротит forcesWithin).
bool ExactStep::shakeBonds(BondShake& shake, const std::vector<Body>& before, Forces& forces, int pass, Real h) const {
    if (shakeDiverged(shake, before, forces, pass, h)) {
        forces.resolved = false;
        return false;
    }
    const std::vector<Body> end = endOf(before, forces.rates, h);
    shake.errors.clear();
    for (const Joint& joint : m_joints)
        for (const Bond& bond : joint.bonds(end, end)) shake.errors.push_back(bond.error);
    shake.bias.resize(shake.errors.size(), 0);
    Real error = 0, along = 0, squared = 0;
    for (size_t k = 0; k < shake.errors.size(); ++k) {
        error = std::max(error, abs(shake.errors[k]));
        if (k < shake.previousErrors.size()) {
            along += shake.errors[k] * shake.previousErrors[k];
            squared += shake.previousErrors[k] * shake.previousErrors[k];
        }
    }
    forces.resolved = error <= kBondResolved;
    // Со второго прохода оба нарушения получены при одних и тех же уточнённых ускорениях, и их
    // можно сравнивать. Поправка «−2 C / h» верна по касательной; тело поворачивается, и настоящий
    // отклик отличается от касательного в одно и то же число раз. Это число видно по тому, какая
    // доля прошлого нарушения осталась, и поправка делится на него (ускорение Эйткена). Если
    // нарушение всё равно не убывает хотя бы вдвое за проход, отрезок слишком длинен.
    if (pass >= 2 && squared > 0)
        shake.relaxation = std::min(Real(1.5), std::max(Real(0.25), shake.relaxation / (1 - along / squared)));
    if (!forces.resolved && (pass == kMaxBondPasses || (pass >= 3 && error > shake.previousError / 2))) return false;
    for (size_t k = 0; k < shake.errors.size(); ++k) shake.bias[k] -= shake.relaxation * 2 * shake.errors[k] / h;
    shake.previousError = error;
    shake.previousErrors = shake.errors;
    return true;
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
