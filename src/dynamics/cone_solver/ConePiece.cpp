// Кадр куска целиком — solveFrame, читать с неё. Накат, толчок и раздвигание, из которых он сложен, — сразу под ней,
// потом общий со столбиками подшаг, потом сдвиги, вращение и скорости тел.

#include "ConePiece.hpp"
#include "ConeMath.hpp"
#include "JointedPieceEnergy.hpp"
#include "body/PoseIntegration.hpp"
#include "math/FloatLanes.hpp"

#include <algorithm>

namespace kp {
namespace {

using Twist = ConeSolver::Twist;

// Шагов Ньютона за толчок: бюджет (шагов Ньютона × тел за кадр) делится на число толчков и тел куска, чтобы кадр
// ломающегося столбика не рос без предела. Не больше kMostNewtonSteps.
constexpr int kMostNewtonSteps = 30;
// Остров, который решается точно целиком: столбик из 400 кубов ещё может устоять, и с меньшим бюджетом его роняет
// слабый рывок.
constexpr NewtonLimits kWholeIslandLimits{36000, 3};
// Столбик внутри острова, который уже рушится и считается проходами: тут хватает половины.
constexpr NewtonLimits kPillarLimits{18000, 1};

constexpr Real kStillPieceShare = Real(1e-5); // доля прибавки скорости от внешних сил за кадр
constexpr int kMostRaises = 6;                // раз за кадр поднимается инерция натянутых звеньев
// Отменённых толчков за кадр, после которых в задачу входят и точки ближе kNearMargin: иначе каждая встреча — ещё один
// отменённый толчок. Все точки куска брать нельзя: у цепи в рывке их сотни, давит десяток, а считались бы все.
constexpr int kMostCancelledKicks = 2;
constexpr float kNearMargin = 0.05f; // м

// Сдвиг и поворот тела на travel, м и рад, — как advancePose за подшаг.
void movePose(BodyState& state, const Twist& travel) {
    state.deltaPosition = state.deltaPosition + toFloat(unpacked(travel.linear));
    const auto turn = product<float>({toFloat(unpacked(Real(0.5) * travel.angular)), 0}, state.deltaRotation);
    state.deltaRotation = normalized<float>(
        {state.deltaRotation.vectorPart + turn.vectorPart, state.deltaRotation.scalarPart + turn.scalarPart});
}

// Укорачивает скорость до предела limit. Ответ — была ли она больше.
bool limitSpeed(Lanes& velocity, Real limit) {
    const Real speedSquared = sum(velocity * velocity);
    if (!(speedSquared > limit * limit)) return false;
    velocity *= limit / sqrt(speedSquared);
    return true;
}

} // namespace

// Кадр: накат там, где ни одна точка не меняет состояния — держит, скользит или открыта, — и решение там, где меняет.
bool ConePiece::solveFrame(const Piece& piece) {
    begin(piece, m_frame.substeps + 1, kWholeIslandLimits);

    for (int kick = 0; kick <= m_frame.substeps;) {
        rememberVelocities();
        const int idleKicks = m_solver.coast().run(kick, m_frame.substeps);
        const bool isDone = idleKicks ? finishCoast(kick) : solveKick(kickAt(kick));
        if (isDone) kick += std::max(1, idleKicks);
    }

    if (m_problem.hasJoints())
        correctEnergy(m_frame, m_island, piece, {m_totals.outsideWork, m_totals.isWorkCounted}, m_solver.bodies());
    pushOut(); // портит разложение решателя, поэтому идёт после последнего толчка

    const bool still = wasStill();
    if (still)
        stopBodies();
    else
        writeVelocities();
    m_problem.storeImpulses(); // сочленениям нужны уже записанные скорости
    return still;
}

// Задача куска на кадр из kicks толчков.
void ConePiece::begin(const Piece& piece, int kicks, NewtonLimits limits) {
    m_totals = {};
    m_turns.clear();
    m_problem.build(piece);
    const int affordable = int(limits.budget / (size_t(kicks) * bodyCount()));
    m_mostNewtonSteps = std::min(kMostNewtonSteps, std::max(limits.leastPerKick, affordable));
}

// Тела — туда, куда их донёс накат с толчка firstKick: столько толчков подряд прошло без решения.
bool ConePiece::finishCoast(int firstKick) {
    const StepArray<Twist>& travel = solverTravel();
    if (!acceptTravel({true, 1, size_t(firstKick)}, travel)) return false;

    moveBodies(travel);
    m_problem.addTravel(m_solver.maxPointTravel());
    m_totals.path += m_solver.maxPointTravel();
    m_totals.isWorkCounted = false;
    m_turns.clear();
    return true;
}

ConePiece::Kick ConePiece::kickAt(int number) const {
    const bool moves = number < m_frame.substeps;
    const bool isHalf = number == 0 || !moves;
    return {moves, isHalf ? Real(0.5) : Real(1), moves ? size_t(number) : m_frame.lookAheadStage()};
}

bool ConePiece::solveKick(const Kick& kick) {
    updateProblem();
    turnFreely(kick);

    // Последний толчок равен половине предыдущего, пока точки не расходятся, не сходятся и не скользят. Решать его не
    // пришлось, но мосты сверяются и с этим взглядом на подшаг дальше кадра.
    if (!kick.moves && m_solver.tryHalfPreviousKick()) {
        m_totals.outsideWork += m_solver.takeOutsideWork();
        limitSpeeds();
        if (m_problem.hasOutsidePoints()) recordTravel(kick.stage, substepTravel());
        return true;
    }

    m_solver.solve(kick.share, kick.moves, m_mostNewtonSteps);
    const Real outsideWork = m_solver.takeOutsideWork(); // у отменённого толчка она пропадает
    if (kick.moves && steadyStretchedJoints()) return false;

    limitSpeeds();
    const StepArray<Twist>& travel = substepTravel();
    if (!acceptTravel(kick, travel)) return false;

    m_totals.outsideWork += outsideWork;
    if (!kick.moves) return true;
    finishTurns();
    moveBodies(travel);
    m_problem.finishSubstep();
    m_totals.path += m_solver.maxPointTravel();
    return true;
}

// Касания, зазоры и плечи — по нынешним позам тел.
void ConePiece::updateProblem() {
    if (m_problem.areContactsOutdated()) m_problem.findContactsAgain();
    if (m_problem.hasDrifted()) m_problem.refreshFromPoses();
}

// Звенья, которые натяжение качает быстрее подшага, получают большую инерцию, и толчок решается снова.
bool ConePiece::steadyStretchedJoints() {
    if (!m_problem.hasJoints() || m_totals.raisedInertia >= kMostRaises) return false;
    if (!m_problem.steadyJoints(Real(1 << m_totals.raisedInertia), m_velocitiesBeforeKick)) return false;

    ++m_totals.raisedInertia;
    restoreVelocities();
    return true;
}

// Сверяет сдвиг тел с точками вне задачи. Зазоры целы — остров принимает его как проверенный, если тела и правда
// сдвинутся, а не примеряют подшаг дальше кадра. Закрылся зазор хоть у одной — толчок отменяется: такие точки входят в
// задачу, скорости тел возвращаются к прежним, и ответ — false.
bool ConePiece::acceptTravel(const Kick& kick, const StepArray<Twist>& travel) {
    if (!m_problem.hasOutsidePoints()) return true;
    recordTravel(kick.stage, travel);
    if (!m_island.findJoiningPoints(m_problem.piece(), kick.stage, 0)) {
        if (kick.moves) m_island.acceptCheckedShift(m_problem.piece());
        return true;
    }

    restoreVelocities();
    if (++m_totals.cancelledKicks > kMostCancelledKicks)
        m_island.findJoiningPoints(m_problem.piece(), kick.stage, kNearMargin);
    m_problem.takeInJoiningPoints();
    return false;
}

void ConePiece::rememberVelocities() {
    if (!m_problem.hasOutsidePoints() && !m_problem.hasJoints()) return;
    m_velocitiesBeforeKick.resize(bodyCount());
    for (size_t i = 0; i < bodyCount(); ++i) m_velocitiesBeforeKick[i] = m_solver.bodies()[i].velocity;
}

void ConePiece::restoreVelocities() {
    for (size_t i = 0; i < bodyCount(); ++i) m_solver.bodies()[i].velocity = m_velocitiesBeforeKick[i];
}

// Глубоко вошедшие тела расходятся сдвигом поз, а не скоростью: энергии это не прибавляет. Сдвиг не должен
// довести до касания точку вне задачи, поэтому берётся его безопасная доля.
void ConePiece::pushOut() {
    if (!m_solver.pushOut({kRestDepth, m_frame.step.pushSpeed * m_frame.duration()}, m_mostNewtonSteps)) return;
    Real share = 1;
    if (m_problem.hasOutsidePoints()) {
        const size_t stage = m_frame.pushOutStage();
        recordTravel(stage, solverTravel());
        share = m_island.safeFraction(m_problem.piece(), stage);
        recordTravel(stage, solverTravel(share));
    }
    moveBodies(solverTravel(share));
    m_problem.addTravel(m_solver.maxPointTravel());
}

// Стоял ли кусок: его держит только неподвижная опора, и самая быстрая точка прошла за кадр не больше
// kStillPieceShare · a · T², где a — наибольшее ускорение от внешних сил, T — длительность кадра.
bool ConePiece::wasStill() {
    if (!m_problem.isHeldByFixedBodies()) return false;

    const Real acceleration = m_solver.forceSpeed() / m_frame.h;
    const Real stillSpeed = kStillPieceShare * acceleration * m_frame.duration(); // м/с
    return m_totals.path <= stillSpeed * m_frame.duration() &&
           m_solver.maxPointTravel() <= stillSpeed * m_frame.h;
}

// Столбики (Pillars) зовут кусок на подшагах, общих с проходами: тела двигает общий подшаг, а не кусок.
// Затухание применяет общий подшаг, поэтому в решателе оно выключено.
void ConePiece::beginFrame(const Piece& piece) {
    begin(piece, m_frame.substeps, kPillarLimits);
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
    readVelocities();
    if (!m_solver.coast().runOnce(1, true)) m_solver.solve(1, true, m_mostNewtonSteps);
    writeVelocities();
    m_problem.finishSubstep();
}

void ConePiece::finishFrame() {
    m_solver.coast().applyToPatches();
    pushOut();
    m_problem.storeImpulses();
}

// За подшаг по скоростям толчка.
const StepArray<Twist>& ConePiece::substepTravel() {
    m_travel.resize(bodyCount());
    for (size_t i = 0; i < bodyCount(); ++i) m_travel[i] = all(m_frame.h) * m_solver.bodies()[i].velocity;
    return m_travel;
}

// Доля share того, что насчитал решатель: накат или раздвигание.
const StepArray<Twist>& ConePiece::solverTravel(Real share) {
    m_travel.resize(bodyCount());
    for (size_t i = 0; i < bodyCount(); ++i) m_travel[i] = all(share) * m_solver.displacement(i);
    return m_travel;
}

// Сдвиги — в остров, на этап stage: по ним сверяются точки вне задачи.
void ConePiece::recordTravel(size_t stage, const StepArray<Twist>& travel) {
    for (size_t i = 0; i < bodyCount(); ++i)
        m_island.displacement(stage, memberAt(i)) = {__builtin_convertvector(travel[i].linear, Float4),
                                                     __builtin_convertvector(travel[i].angular, Float4)};
}

void ConePiece::moveBodies(const StepArray<Twist>& travel) {
    for (size_t i = 0; i < bodyCount(); ++i) movePose(stateAt(i), travel[i]);
}

// Тело с неравными главными моментами вращается и без внешнего момента. У свободного тела это поворот с постоянным
// моментом импульса (GyroscopicTurn), у звена — прибавка скорости от гироскопического момента.
void ConePiece::turnFreely(const Kick& kick) {
    if (!m_problem.hasGyroscopicTorque()) return;
    if (m_problem.hasJoints()) {
        m_solver.rememberFrameStart();
        applyGyroscopicTorque(kick.share * m_frame.h);
    } else {
        startTurns(kick.moves);
    }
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

// Угловые скорости перед толчком — из момента импульса и позы (GyroscopicTurn).
void ConePiece::startTurns(bool bodiesMove) {
    m_turns.resize(bodyCount());
    for (size_t i = 0; i < bodyCount(); ++i) {
        const size_t body = bodyAt(i);
        const BodySolverData& data = m_frame.list.bodyData[body];
        if (!data.hasGyroscopicTorque) continue;
        const auto orientation = orientationNow(m_frame.states[body], m_frame.bodies[body].orientation);
        Lanes& angular = m_solver.bodies()[i].velocity.angular;
        angular = packed(m_turns[i].start(unpacked(angular), orientation, data, bodiesMove ? float(m_frame.h) : 0.0f));
    }
}

void ConePiece::finishTurns() {
    for (size_t i = 0; i < m_turns.size(); ++i) {
        GyroscopicTurn& turn = m_turns[i];
        if (!turn.isTurning()) continue;
        const ConeBody& body = m_solver.bodies()[i];
        turn.finish(unpacked(combineRows(body.inertia, body.velocity.angular - packed(turn.startSpin()))));
    }
}

void ConePiece::limitSpeeds() {
    for (size_t i = 0; i < bodyCount(); ++i) {
        Twist& velocity = m_solver.bodies()[i].velocity;
        const bool wasTooFast = limitSpeed(velocity.linear, kMaxLinearSpeed);
        const Real mostSpin = spinLimit(m_frame.list.bodyData[bodyAt(i)], m_frame.maxSpin);
        const bool wasSpunTooFast = limitSpeed(velocity.angular, mostSpin);
        if (wasTooFast || wasSpunTooFast) m_totals.isWorkCounted = false;
    }
}

// Скорости тел после проходов, без прибавок, которые толчок прибавит сам: от прошлых импульсов и от сил.
void ConePiece::readVelocities() {
    const StepArray<Twist>& contactGain = m_solver.contactGain();
    for (size_t i = 0; i < bodyCount(); ++i) {
        const BodyState& state = stateAt(i);
        ConeBody& body = m_solver.bodies()[i];
        body.velocity = Twist{packed(toReal(state.linearVelocity)), packed(toReal(state.angularVelocity))} -
                        contactGain[i] - body.gain;
    }
}

void ConePiece::writeVelocities() {
    for (size_t i = 0; i < bodyCount(); ++i) {
        const Twist& velocity = m_solver.bodies()[i].velocity;
        stateAt(i).linearVelocity = toFloat(unpacked(velocity.linear));
        stateAt(i).angularVelocity = toFloat(unpacked(velocity.angular));
    }
}

// Кусок стоял: скорости тел — точный ноль, позы — как в начале кадра.
void ConePiece::stopBodies() {
    for (size_t i = 0; i < bodyCount(); ++i) {
        stateAt(i) = BodyState{};
        stateAt(i).deltaRotation.scalarPart = 1;
    }
}

} // namespace kp
