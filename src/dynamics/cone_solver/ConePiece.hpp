#pragma once
// Кусок острова — тела, связанные точками, которые давят, — решается отдельно от остального острова, от
// начала кадра до конца: опора и трение вместе, одной точной задачей (ConeSolver).
//
// Кадр из n подшагов кусок проходит за n + 1 толчок: мгновенную прибавку скорости от сил и касаний. Между
// толчками он сдвигает тела и сверяет их путь с точками, которые пока вне задачи. Закрылся зазор хоть у одной —
// толчок отменяется, точка входит в задачу, и он решается снова. В конце кусок записывает скорости в состояния
// тел, а импульсы — в касания. Его зовут острова (ConeIslands) и столбики (Pillars).
//
// Здесь — ход по кадру. Как касания становятся задачей решателя и обратно — PieceProblem.

#include "PieceProblem.hpp"
#include "math/LaneVectors.hpp"

namespace kp {

// Свободный поворот тела с неравными главными моментами. Помнит момент импульса: его меняют только толчки, а угловая
// скорость каждый раз находится из него и позы. Пересчёт из скорости терял бы на каждом подшаге долю вращения вокруг
// вертикали.
class GyroscopicTurn {
public:
    bool isTurning() const { return m_isTurning; }

    // Угловая скорость перед толчком, рад/с. Если тело после него поворачивается, это скорость середины подшага h, с
    // (FreeTurn::middle); перед последним толчком h = 0, и это скорость в самой позе.
    Vector3 start(Vector3 velocity, const FloatRotation& orientation, const BodySolverData& data, float h) {
        const Float3 inertia = data.principalInertia;
        if (!m_isTurning) {
            const Float3 spin = orientation.rotateInverse(toFloat(velocity));
            m_momentum = toReal(orientation.rotate(Float3{inertia.x * spin.x, inertia.y * spin.y, inertia.z * spin.z}));
            m_isTurning = true;
        }
        const Float3 momentum = orientation.rotateInverse(toFloat(m_momentum));
        const Float3 spin = orientation.rotate(
            Float3{momentum.x / inertia.x, momentum.y / inertia.y, momentum.z / inertia.z});
        m_startSpin = toReal(h > 0 ? freeTurn(spin, orientation, data, h).middle : spin);
        return m_startSpin;
    }
    Vector3 startSpin() const { return m_startSpin; }

    // Толчок состоялся: impulse — момент, который он передал телу, Н·м·с.
    void finish(Vector3 impulse) { m_momentum += impulse; }

private:
    Vector3 m_momentum;  // кг·м²/с
    Vector3 m_startSpin; // рад/с: угловая скорость до толчка
    bool m_isTurning = false;
};

class ConePiece {
public:
    ConePiece(const ConeFrame& frame, IslandGraph& island) : m_frame(frame), m_island(island) {}
    // Задача помнит, где лежит решатель, поэтому копировать кусок нельзя.
    ConePiece(const ConePiece&) = delete;
    ConePiece& operator=(const ConePiece&) = delete;

    // Решает кусок за весь кадр. Состояния тел — в states кадра, импульсы — в касаниях, сдвиги по этапам — в
    // острове. Ответ — стоял ли кусок: тогда скорости его тел — точный ноль, а позы прежние.
    bool solveFrame(const Piece& piece);

    // Кусок в острове, где остальные касания решают проходы: силы и сдвиг тел у них общие, подшаг — подшаг
    // кадра. Задача собирается в beginFrame; за подшаг — applyWarmStart, проходы, solveContacts; в конце кадра —
    // finishFrame.
    void beginFrame(const Piece& piece);
    void applyWarmStart(); // импульсы прошлого подшага — скоростям тел
    void solveContacts();  // касания куска — точно, при скоростях, которые дали проходы
    void finishFrame();    // импульсы — в касания

private:
    using Twist = ConeSolver::Twist;
    // Один из n + 1 толчков кадра.
    struct Kick {
        bool moves;   // последний толчок тела не двигает
        Real part;    // доля прибавки скорости от сил: крайние толчки — половинные
        size_t stage; // этап, на который записываются сдвиги тел
    };

    // Кусок и его i-е тело: место в острове, номер в мире и состояние.
    size_t bodyCount() const { return m_problem.piece().bodyCount(); }
    int memberAt(size_t i) const { return m_island.memberOf(m_problem.piece(), i); }
    size_t bodyAt(size_t i) const { return size_t(m_island.members[memberAt(i)].body); }
    BodyState& stateAt(size_t i) { return m_frame.states[bodyAt(i)]; }
    // Сдвиг и поворот каждого тела за подшаг по скоростям толчка, м и рад.
    auto substepTravel();

    // Ход по толчкам кадра.
    int newtonStepsFor(int kicks) const;
    Real runKicks(int mostNewtonSteps);
    int coastKicks(int kick, int idleKicks, Real& moved);
    int solveKick(int number, int mostNewtonSteps, Real& moved);
    Kick kickAt(int number) const;
    void updateProblem();
    void applyGyroscopicEffects(const Kick& kick);
    void finishHalvedKick(const Kick& kick);
    bool steadyStretchedJoints();
    void pushOut(int mostNewtonSteps);
    bool wasStill(Real moved);
    Real largestForceAcceleration();

    // Сверка с точками вне задачи.
    void rememberVelocities();
    void restoreVelocities();
    template<class DisplacementOf> void recordDisplacements(size_t stage, const DisplacementOf& displacementOf);
    template<class DisplacementOf>
    bool cancelsKick(size_t stage, bool commitsShift, const DisplacementOf& displacementOf);

    // Скорости и позы тел.
    void applyGyroscopicTorque(Real duration);
    void startTurns(bool bodiesMove);
    void finishTurns();
    void limitSpeeds();
    void shiftBodies(Real share);
    void advanceBodies();
    void readBodyVelocities();
    void writeBodyVelocities(bool still);

    const ConeFrame& m_frame;
    IslandGraph& m_island;
    ConeSolver m_solver;
    PieceProblem m_problem{m_frame, m_island, m_solver};
    StepArray<GyroscopicTurn> m_turns;       // по телам куска; пусто, если момент импульса ещё не посчитан
    StepArray<Twist> m_velocitiesBeforeKick; // по телам куска: к ним толчок возвращается, если его отменили
    int m_raisedInertia = 0;                 // раз за кадр поднята инерция натянутых звеньев
    int m_cancelledKicks = 0;                // толчков, отменённых за кадр
    Real m_outsideWork = 0;                  // Дж за кадр: работа касаний, упоров и сопротивления среды
    bool m_isEnergyCounted = true;           // вся такая работа кадра посчитана: не было наката и предела скорости
};

} // namespace kp
