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

#include "PieceProblem.h"

namespace kp {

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

    // Кусок и его i-е тело: место в острове, номер в мире и состояние.
    size_t bodyCount() const { return m_problem.piece().bodyCount(); }
    int memberAt(size_t i) const { return m_island.memberOf(m_problem.piece(), i); }
    size_t bodyAt(size_t i) const { return size_t(m_island.members[memberAt(i)].body); }
    BodyState& stateAt(size_t i) { return m_frame.states[bodyAt(i)]; }

    // Ход по толчкам кадра.
    int newtonStepsFor(int kicks) const;
    Real runKicks(int mostNewtonSteps);
    int coastKicks(int kick, int idleKicks, Real& moved);
    int solveKick(int kick, int mostNewtonSteps, Real& moved);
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
    // Момент импульса тела с неравными главными моментами, кг·м²/с. Его меняют только толчки, а угловая скорость
    // находится из него: пересчёт из скорости терял бы на каждом подшаге долю вращения вокруг вертикали.
    struct TurningBody {
        Vector3 momentum;
        Vector3 startSpin; // рад/с: угловая скорость до толчка
        bool isTurning = false;
    };
    StepArray<TurningBody> m_turning; // по телам куска; пусто, если момент импульса ещё не посчитан
    StepArray<Twist> m_velocitiesBeforeKick; // по телам куска: к ним толчок возвращается, если его отменили
    int m_raisedInertia = 0;                 // раз за кадр поднята инерция натянутых звеньев
    int m_cancelledKicks = 0;                // толчков, отменённых за кадр
    Real m_outsideWork = 0;                  // Дж за кадр: работа касаний, упоров и сопротивления среды
    bool m_isEnergyCounted = true;           // вся такая работа кадра посчитана: не было наката и предела скорости
};

} // namespace kp
