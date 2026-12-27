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

// Сколько шагов Ньютона вправе сделать кусок.
struct NewtonLimits {
    size_t budget;    // шагов Ньютона × тел за кадр
    int leastPerKick; // шагов за толчок, не меньше: и там, где бюджет кончился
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
        Real share;   // доля прибавки скорости от сил: крайние толчки — половинные
        size_t stage; // этап, на котором сдвиги тел сверяются с точками вне задачи
    };
    // Что накопилось с начала кадра.
    struct FrameTotals {
        Real path = 0;             // м: путь самой быстрой точки
        Real outsideWork = 0;      // Дж: работа касаний, упоров и сопротивления среды
        bool isWorkCounted = true; // такая работа посчитана вся: не было наката и предела скорости
        int raisedInertia = 0;     // раз поднята инерция натянутых звеньев
        int cancelledKicks = 0;    // отменено толчков
    };

    // Ход по кадру. Ответ finishCoast и solveKick — состоялись ли толчки: если нет, их проходят снова.
    void begin(const Piece& piece, int kicks, NewtonLimits limits);
    bool finishCoast(int firstKick);
    bool solveKick(const Kick& kick);
    Kick kickAt(int number) const;
    void pushOut();
    bool wasStill();

    // Перед толчком: точки — по позам тел, угловые скорости — с гироскопическим моментом.
    void updateProblem();
    void turnFreely(const Kick& kick);
    void applyGyroscopicTorque(Real duration);
    void startTurns(bool bodiesMove);
    void finishTurns();

    // Отмена толчка: скорости тел возвращаются к тем, что были до него.
    void rememberVelocities();
    void restoreVelocities();
    bool steadyStretchedJoints();
    bool acceptTravel(const Kick& kick, const StepArray<Twist>& travel);

    // Сдвиги и повороты тел куска, м и рад. Ответ живёт до следующего вызова substepTravel или solverTravel.
    const StepArray<Twist>& substepTravel();
    const StepArray<Twist>& solverTravel(Real share = 1);
    void recordTravel(size_t stage, const StepArray<Twist>& travel);
    void moveBodies(const StepArray<Twist>& travel);

    // Скорости тел между решателем и состояниями кадра.
    void limitSpeeds();
    void readVelocities();
    void writeVelocities();
    void stopBodies();

    // i-е тело куска: место в острове, номер в мире и состояние.
    size_t bodyCount() const { return m_problem.piece().bodyCount(); }
    int memberAt(size_t i) const { return m_island.memberOf(m_problem.piece(), i); }
    size_t bodyAt(size_t i) const { return size_t(m_island.members[memberAt(i)].body); }
    BodyState& stateAt(size_t i) { return m_frame.states[bodyAt(i)]; }

    const ConeFrame& m_frame;
    IslandGraph& m_island;
    ConeSolver m_solver;
    PieceProblem m_problem{m_frame, m_island, m_solver};
    FrameTotals m_totals;
    int m_mostNewtonSteps = 0; // шагов Ньютона за толчок, не больше
    // По телам куска:
    StepArray<Twist> m_velocitiesBeforeKick; // м/с и рад/с
    StepArray<Twist> m_travel;               // память ответа substepTravel и solverTravel
    StepArray<GyroscopicTurn> m_turns;       // пусто, если момент импульса ещё не посчитан
};

} // namespace kp
