#pragma once
// Круги: толчок, в котором какая-то точка меняет состояние, решается кругами проксимального метода.
//
// Каждый круг (ProximalRound) — выпуклая задача с податливостью ε. Следующий круг начинается с импульсов
// предыдущего, и так до тех пор, пока ответ не станет законом Кулона. Здесь решается, как вести круги: какую
// взять податливость, с какой точностью решать и когда остановиться. В покое ответ должен быть точным, и
// держащая точка не должна ползти. В ударе хватает точности, которую потом добирают следующие толчки. Тело на
// неподвижной опоре решается сразу одной задачей (SingleBodySolver).

#include "ConeKick.hpp"
#include "ProximalRound.hpp"
#include "SingleBodySolver.hpp"

namespace kp {

class ConeRounds {
public:
    using Twist = ConeKick::Twist;
    ConeRounds(ConeSystem& system, ConeKick& kick)
        : m_system(system), m_kick(kick), m_round(system), m_singleBody(system) {}

    // Новый кадр: покой и удар различаются заново.
    void startFrame() { m_isQuiet = m_hasStruck = m_isCareful = false; }
    // Решает толчок, не делая больше maxSteps шагов метода Ньютона. Скорости тел остаются в system.velocity и в
    // телах, импульсы — в площадках.
    void solve(int maxSteps);
    // Раздвигает глубокие точки сдвигом поз: точки глубже depth идут к поверхности, но не дальше maxShift, м. Ответ —
    // скорости сдвига тел в system.velocity.
    void pushOut(Real depth, Real maxShift, int maxSteps);

private:
    // Наибольшие, м/с: нарушение закона Кулона у держащих и у скользящих точек, скорость точек друг
    // относительно друга и скорость, которую опора точки дала бы её массе.
    struct Violation {
        Real holding, sliding, relativeSpeed, supportSpeed;
    };

    Violation lookAtPoints();
    void markSlidingPoints();
    Violation measureViolation();
    void judgeKick(const Violation& off);
    bool solveSingleBody();
    void runRounds(Violation off, int maxSteps);
    void solveRound(const Violation& off, int maxSteps);
    Real chooseSoftness(const Violation& off) const;
    bool isConverged(const Violation& off, int round) const;
    void commit();
    void solvePushOut(Real fastest, Real allowed, int stepLimit);

    ConeSystem& m_system;
    ConeKick& m_kick;
    ProximalRound m_round;
    SingleBodySolver m_singleBody;
    StepArray<Twist> m_startVelocity;    // по телам: скорости, с которых начинается первый круг
    StepArray<Twist> m_previousVelocity; // по телам: скорости до толчка; по ним видно, какие точки скользят
    Real m_warmSpeed = 0;                // м/с: скорость от прежних импульсов, пока нарушение закона её не подняло
    Real m_lastSoftness = 0;             // податливость ε = m/ρ последнего решённого круга
    bool m_isQuiet = false;              // толчок — покой, а не удар
    bool m_hasStruck = false;            // удар в этом кадре уже был
    bool m_isCareful = false;            // в этом кадре жёсткий круг уже не сходился: твердеть постепенно
};

} // namespace kp
