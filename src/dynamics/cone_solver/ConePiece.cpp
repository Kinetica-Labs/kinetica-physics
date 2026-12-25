// Ход куска по кадру: толчок за толчком до конца (схема Верле «толчок — сдвиг — толчок», как в ConeSolver).
//
// Кадр из n подшагов — n + 1 толчок. Перед толчком кусок сверяет зазоры с позами (PieceProblem), после
// него — сдвиг тел с точками, которые пока вне задачи (IslandGraph). Закрылся зазор — толчок отменён, точка в
// задаче, и он решается снова. Пока ни одна точка не меняет своего состояния — держит, скользит или открыта, —
// решать нечего, и решатель проходит такие подшаги разом, накатом (coast). В конце кусок раздвигает глубоко
// вошедшие тела, записывает скорости и импульсы и отвечает, стоял ли он.

#include "ConePiece.h"
#include "ConeMath.h"
#include "JointedPieceEnergy.h"
#include "body/PoseIntegration.h"
#include "math/FloatLanes.h"

#include <algorithm>

namespace kp {
namespace {

using Twist = ConeSolver::Twist;

// Шагов Ньютона за толчок: бюджет kNewtonBudget (шагов Ньютона × тел за кадр) делится на число толчков и тел
// куска, чтобы кадр ломающегося столбика не рос без предела. Не больше kMostNewtonSteps; кусок, решаемый за
// весь кадр (solveFrame), получает не меньше kLeastNewtonSteps.
constexpr int kMostNewtonSteps = 30;
constexpr int kLeastNewtonSteps = 3;
constexpr size_t kNewtonBudget = 36000; // хватает столбику из 400 кубов: с меньшим он падал от рывка

constexpr Real kStillPieceShare = Real(1e-5); // доля прибавки скорости от внешних сил за кадр
constexpr int kMostRaises = 6; // раз за кадр поднимается инерция натянутых звеньев
constexpr int kMostCancelledKicks = 2;        // отменённых толчков за кадр; потом — все точки куска сразу

// Сдвиг и поворот тела на travel, м и рад, — как advancePose за подшаг.
void movePose(BodyState& state, const Twist& travel) {
    state.deltaPosition = state.deltaPosition + toFloat(unpacked(travel.linear));
    const auto turn = product<float>({toFloat(unpacked(Real(0.5) * travel.angular)), 0}, state.deltaRotation);
    state.deltaRotation = normalized<float>(
        {state.deltaRotation.vectorPart + turn.vectorPart, state.deltaRotation.scalarPart + turn.scalarPart});
}

} // namespace

bool ConePiece::solveFrame(const Piece& piece) {
    m_cancelledKicks = 0;
    m_raisedInertia = 0;
    m_outsideWork = 0;
    m_isEnergyCounted = true;
    m_turning.clear();
    m_problem.build(piece);

    const int mostNewtonSteps = std::max(kLeastNewtonSteps, newtonStepsFor(m_frame.substeps + 1));
    const Real moved = runKicks(mostNewtonSteps); // м: путь самой быстрой точки за кадр
    if (m_problem.hasJoints())
        correctEnergy(m_frame, m_island, piece, {m_outsideWork, m_isEnergyCounted}, m_solver.bodies());

    // Раздвигание портит разложение решателя, поэтому оно идёт после последнего толчка.
    pushOut(mostNewtonSteps);
    const bool still = wasStill(moved);
    writeBodyVelocities(still);
    m_problem.storeImpulses();
    return still;
}

// Все толчки кадра. Ответ — путь самой быстрой точки за кадр, м.
Real ConePiece::runKicks(int mostNewtonSteps) {
    Real moved = 0;
    for (int kick = 0; kick <= m_frame.substeps;) {
        rememberVelocities();
        const int idleKicks = m_solver.coast().run(kick, m_frame.substeps);
        kick = idleKicks ? coastKicks(kick, idleKicks, moved) : solveKick(kick, mostNewtonSteps, moved);
    }
    return moved;
}

// Накат: idleKicks толчков подряд без решения. Ответ — номер следующего толчка.
int ConePiece::coastKicks(int kick, int idleKicks, Real& moved) {
    const auto displacementOf = [&](size_t i) { return m_solver.displacement(i); };
    if (cancelsKick(size_t(kick), true, displacementOf)) return kick;
    m_isEnergyCounted = false;
    m_turning.clear();
    shiftBodies(1);
    moved += m_solver.maxPointTravel();
    return kick + idleKicks;
}

// Один решаемый толчок. Ответ — номер следующего: тот же, если толчок отменён.
int ConePiece::solveKick(int kick, int mostNewtonSteps, Real& moved) {
    const bool moves = kick < m_frame.substeps;                  // последний толчок тела не двигает
    const Real part = kick == 0 || !moves ? Real(0.5) : Real(1); // крайние толчки — половинные
    const auto displacementOf = [&](size_t i) { return all(m_frame.h) * m_solver.bodies()[i].velocity; };

    if (m_problem.areContactsOutdated()) m_problem.findContactsAgain();
    if (m_problem.hasDrifted()) m_problem.refreshFromPoses();
    if (m_problem.hasGyroscopicTorque()) {
        if (m_problem.hasJoints()) {
            m_solver.rememberFrameStart();
            applyGyroscopicTorque(part * m_frame.h);
        } else startTurns(moves);
    }
    // Последний толчок равен половине предыдущего, пока точки не расходятся, не сходятся и не скользят.
    if (!moves && m_solver.tryHalfPreviousKick()) {
        limitSpeeds();
        m_outsideWork += m_solver.takeOutsideWork();
        // Решать толчок не пришлось, но мосты сверяются и с этим взглядом на подшаг дальше кадра.
        if (m_problem.hasOutsidePoints()) recordDisplacements(m_frame.lookAheadStage(), displacementOf);
        return kick + 1;
    }

    m_solver.solve(part, moves, mostNewtonSteps);
    const Real outsideWork = m_solver.takeOutsideWork();
    if (moves && m_problem.hasJoints() && m_raisedInertia < kMostRaises &&
        m_problem.steadyJoints(Real(1 << m_raisedInertia), m_velocitiesBeforeKick)) {
        ++m_raisedInertia;
        restoreVelocities();
        return kick;
    }
    limitSpeeds();
    if (cancelsKick(moves ? size_t(kick) : m_frame.lookAheadStage(), moves, displacementOf)) return kick;
    m_outsideWork += outsideWork;
    if (moves) {
        finishTurns();
        advanceBodies();
        moved += m_solver.maxPointTravel();
    }
    return kick + 1;
}

// Стоял ли кусок: его держит только неподвижная опора, и самая быстрая точка прошла за кадр не больше
// kStillPieceShare · a · T², где a — наибольшее ускорение от внешних сил, T — длительность кадра.
bool ConePiece::wasStill(Real moved) {
    if (!m_problem.isHeldByFixedBodies()) return false;

    const Real stillSpeed = kStillPieceShare * largestForceAcceleration() * m_frame.duration(); // м/с
    return moved <= stillSpeed * m_frame.duration() && m_solver.maxPointTravel() <= stillSpeed * m_frame.h;
}

// Наибольшее ускорение от внешних сил, м/с²: прибавка скорости за подшаг, делённая на h.
Real ConePiece::largestForceAcceleration() {
    Real largestSquared = 0;
    for (const ConeBody& body : m_solver.bodies())
        largestSquared = std::max(largestSquared, sum(body.gain.linear * body.gain.linear));
    return sqrt(largestSquared) / m_frame.h;
}

// Столбики (Pillars) зовут кусок на подшагах, общих с проходами: тела двигает общий подшаг, а не кусок.
// Затухание применяет общий подшаг, поэтому в решателе оно выключено.
void ConePiece::beginFrame(const Piece& piece) {
    m_problem.build(piece);
    for (ConeBody& body : m_solver.bodies()) body.damp = {all(1), all(1)};
}

void ConePiece::applyWarmStart() {
    if (m_problem.hasDrifted()) {
        m_solver.coast().applyToPatches();
        m_problem.refreshFromPoses();
    }
    const StepArray<Twist>& contactGain = m_solver.contactGain();
    for (size_t i = 0; i < bodyCount(); ++i) {
        BodyState& state = stateAt(i);
        state.linearVelocity = state.linearVelocity + toFloat(unpacked(contactGain[i].linear));
        state.angularVelocity = state.angularVelocity + toFloat(unpacked(contactGain[i].angular));
    }
}

void ConePiece::solveContacts() {
    readBodyVelocities();
    if (!m_solver.coast().runOnce(1, true)) m_solver.solve(1, true, newtonStepsFor(m_frame.substeps));
    writeBodyVelocities(false);
    m_problem.finishSubstep();
}

// Скорости тел после проходов, без прибавок, которые толчок прибавит сам: от прошлых импульсов и от сил.
void ConePiece::readBodyVelocities() {
    const StepArray<Twist>& contactGain = m_solver.contactGain();
    for (size_t i = 0; i < bodyCount(); ++i) {
        const BodyState& state = stateAt(i);
        ConeBody& body = m_solver.bodies()[i];
        body.velocity = Twist{packed(toReal(state.linearVelocity)), packed(toReal(state.angularVelocity))} -
                        contactGain[i] - body.gain;
    }
}

void ConePiece::finishFrame() {
    m_solver.coast().applyToPatches();
    pushOut(newtonStepsFor(m_frame.substeps));
    m_problem.storeImpulses();
}

void ConePiece::rememberVelocities() {
    if (!m_problem.hasOutsidePoints() && !m_problem.hasJoints()) return;
    m_velocitiesBeforeKick.resize(bodyCount());
    for (size_t i = 0; i < bodyCount(); ++i) m_velocitiesBeforeKick[i] = m_solver.bodies()[i].velocity;
}

void ConePiece::restoreVelocities() {
    for (size_t i = 0; i < bodyCount(); ++i) m_solver.bodies()[i].velocity = m_velocitiesBeforeKick[i];
}

// Сдвиги тел на этапе stage: displacementOf(i) — сдвиг и поворот i-го тела куска, м и рад.
template<class DisplacementOf> void ConePiece::recordDisplacements(size_t stage, const DisplacementOf& displacementOf) {
    for (size_t i = 0; i < bodyCount(); ++i) {
        const Twist travel = displacementOf(i);
        m_island.displacement(stage, memberAt(i)) = {__builtin_convertvector(travel.linear, Float4),
                                                     __builtin_convertvector(travel.angular, Float4)};
    }
}

// Закрылся ли зазор у точки вне задачи при сдвиге тел на displacementOf(i), м и рад. Закрылся — толчок отменён:
// такие точки входят в задачу, скорости тел возвращаются к прежним, и задача собирается заново.
// commitsShift — сдвиг настоящий, а не примерка: если зазоры целы, остров принимает его как проверенный.
template<class DisplacementOf>
bool ConePiece::cancelsKick(size_t stage, bool commitsShift, const DisplacementOf& displacementOf) {
    if (!m_problem.hasOutsidePoints()) return false;
    recordDisplacements(stage, displacementOf);
    if (!m_island.findJoiningPoints(m_problem.piece(), stage, 0)) {
        if (commitsShift) m_island.acceptCheckedShift(m_problem.piece());
        return false;
    }

    restoreVelocities();
    m_problem.takeInJoiningPoints(++m_cancelledKicks > kMostCancelledKicks);
    return true;
}

// Гироскопический момент у тел на сочленениях: их поворот по дуге и поднятую инерцию учитывает JointArcs.
void ConePiece::applyGyroscopicTorque(Real duration) {
    for (size_t i = 0; i < bodyCount(); ++i) {
        const size_t body = bodyAt(i);
        const BodySolverData& data = m_frame.list.bodyData[body];
        if (!data.hasGyroscopicTorque) continue;
        BodyState state = m_frame.states[body];
        state.angularVelocity = toFloat(unpacked(m_solver.bodies()[i].velocity.angular));
        kp::applyGyroscopicTorque(state, data, m_frame.bodies[body], float(duration));
        m_solver.bodies()[i].velocity.angular = packed(toReal(state.angularVelocity));
    }
}

// Угловые скорости перед толчком — из момента импульса и позы. Толчок, после которого тело поворачивается, получает
// скорость середины подшага (FreeTurn::middle), последний — скорость в самой позе.
void ConePiece::startTurns(bool bodiesMove) {
    const bool isFirst = m_turning.empty();
    if (isFirst) m_turning.resize(bodyCount());
    for (size_t i = 0; i < bodyCount(); ++i) {
        const size_t body = bodyAt(i);
        const BodySolverData& data = m_frame.list.bodyData[body];
        if (!data.hasGyroscopicTorque) continue;
        TurningBody& turning = m_turning[i];
        const auto orientation = product(m_frame.states[body].deltaRotation, toFloat(m_frame.bodies[body].orientation));
        const Float3 inertia = data.principalInertia;
        auto& angular = m_solver.bodies()[i].velocity.angular;
        if (isFirst || !turning.isTurning) {
            const Float3 spin = orientation.rotateInverse(toFloat(unpacked(angular)));
            turning.momentum =
                toReal(orientation.rotate(Float3{inertia.x * spin.x, inertia.y * spin.y, inertia.z * spin.z}));
            turning.isTurning = true;
        }
        const Float3 momentum = orientation.rotateInverse(toFloat(turning.momentum));
        const Float3 spin = orientation.rotate(
            Float3{momentum.x / inertia.x, momentum.y / inertia.y, momentum.z / inertia.z});
        const Float3 start = bodiesMove ? freeTurn(spin, orientation, data, float(m_frame.h)).middle : spin;
        turning.startSpin = toReal(start);
        angular = packed(turning.startSpin);
    }
}

// Толчок состоялся: его импульс — прибавка момента импульса, а сам поворот тела момента не меняет.
void ConePiece::finishTurns() {
    for (size_t i = 0; i < m_turning.size(); ++i) {
        TurningBody& turning = m_turning[i];
        if (!turning.isTurning) continue;
        const ConeBody& body = m_solver.bodies()[i];
        turning.momentum += unpacked(combineRows(body.inertia, body.velocity.angular - packed(turning.startSpin)));
    }
}

void ConePiece::limitSpeeds() {
    for (size_t i = 0; i < bodyCount(); ++i) {
        Twist& velocity = m_solver.bodies()[i].velocity;
        const Real linearSquared = sum(velocity.linear * velocity.linear);
        const Real angularSquared = sum(velocity.angular * velocity.angular);
        const Real spin = spinLimit(m_frame.list.bodyData[bodyAt(i)], m_frame.maxSpin);
        const bool isTooFast = linearSquared > Real(kMaxLinearSpeed) * kMaxLinearSpeed;
        const bool isSpunTooFast = angularSquared > spin * spin;
        if (isTooFast) velocity.linear *= Real(kMaxLinearSpeed) / sqrt(linearSquared);
        if (isSpunTooFast) velocity.angular *= spin / sqrt(angularSquared);
        if (isTooFast || isSpunTooFast) m_isEnergyCounted = false;
    }
}

// Тела — на долю share сдвига, который насчитал решатель (накат или раздвигание).
void ConePiece::shiftBodies(Real share) {
    for (size_t i = 0; i < bodyCount(); ++i) movePose(stateAt(i), all(share) * m_solver.displacement(i));
    m_problem.addTravel(m_solver.maxPointTravel());
}

// Тела — на подшаг по скоростям толчка.
void ConePiece::advanceBodies() {
    for (size_t i = 0; i < bodyCount(); ++i) movePose(stateAt(i), all(m_frame.h) * m_solver.bodies()[i].velocity);
    m_problem.finishSubstep();
}

// Глубоко вошедшие тела расходятся сдвигом поз, а не скоростью: энергии это не прибавляет. Сдвиг не должен
// довести до касания точку вне задачи, поэтому берётся его безопасная доля.
void ConePiece::pushOut(int mostNewtonSteps) {
    if (!m_solver.pushOut({kRestDepth, m_frame.step.pushSpeed * m_frame.duration()}, mostNewtonSteps)) return;
    if (!m_problem.hasOutsidePoints()) {
        shiftBodies(1);
        return;
    }
    const size_t stage = m_frame.pushOutStage();
    const auto wholeShift = [&](size_t i) { return m_solver.displacement(i); };
    recordDisplacements(stage, wholeShift);
    const float safe = m_island.safeFraction(m_problem.piece(), stage);
    recordDisplacements(stage, [&](size_t i) { return all(safe) * m_solver.displacement(i); });
    shiftBodies(safe);
}

void ConePiece::writeBodyVelocities(bool still) {
    for (size_t i = 0; i < bodyCount(); ++i) {
        BodyState& state = stateAt(i);
        const Twist& velocity = m_solver.bodies()[i].velocity;
        state.linearVelocity = toFloat(unpacked(velocity.linear));
        state.angularVelocity = toFloat(unpacked(velocity.angular));
        if (still) {
            state = BodyState{};
            state.deltaRotation.scalarPart = 1;
        }
    }
}

int ConePiece::newtonStepsFor(int kicks) const {
    return std::min(kMostNewtonSteps, std::max(1, int(kNewtonBudget / (size_t(kicks) * bodyCount()))));
}

} // namespace kp
