#pragma once
// Одно тело на опоре без массы (пол, стена, тело, движимое извне): метод Ньютона сразу с законом Кулона
// (Alart, Curnier 1991), предел трения — μ на нынешнюю опору. ProximalRound берёт предел из прошлого круга,
// чтобы матрица острова была симметричной, и кругов нужно несколько. Здесь матрица всего 6 × 6, и симметрия
// ни к чему: производная закона несимметрична, и система решается как есть.

#include "ConeSystem.hpp"

namespace kp {

class SingleBodySolver {
public:
    using Twist = ConeSystem::Twist;
    explicit SingleBodySolver(ConeSystem& system) : m_system(system) {}

    // К закону с точностью tolerance, м/с, от импульсов currentImpulse и скоростей axisVelocity точек; from —
    // скорости тела при импульсах startImpulse. false — не сошёлся: импульсы, скорости точек и скорости тела
    // испорчены.
    bool solve(const Twist& from, Real tolerance);

    // Импульсы — точкам, скорости — точно по ним, и что каждая точка делает. Ответ: ни одна не скользит.
    // share — доля подшага у толчка.
    bool commitSolution(const Twist& from, Real share);

private:
    // Ответ закона точки на нынешний шаг: чего ей не хватает и как закон зависит от скорости. Производная
    // ответа у держащей точки единичная, у скользящей — along g eᵀ + across h hᵀ с образующей g = (1, μ d) и
    // строкой e = (1, tangentCoupling d); d — направление касательной части y, h — поперёк неё. У точки,
    // стоявшей до толчка, закон — конус (Моро), и g равна e; у скользившей tangentCoupling = 0.
    struct Reply {
        Lanes3 lawGap; // Н·с, чего точке не хватает до закона; затем — правая часть шага
        Lanes directionY{}, directionZ{};
        Lanes tangentCoupling{};
        Lanes alongWeight{}, acrossWeight{};
        bool isSliding = false; // хоть одна точка площадки на поверхности
    };
    struct Equations;

    Lanes evaluateLaw(size_t patch);
    void addPoint(size_t patch, Equations& to);
    void addSlidingPoint(const ConePatch& patch, const ConePoints& point, Reply& reply, Lanes3 (&stiffnessRows)[3],
                         Lanes3& answer) const;
    Equations assembleEquations(const Twist& from);
    void updatePoints(const Twist& change);
    void step(const Twist& from);

    ConeSystem& m_system;
    StepArray<Reply> m_replies; // по площадкам
    Real m_tolerance = 0;       // м/с
    Real m_softness = 0;        // ε = m / ρ в матрице шага
    Real m_stiffness = 0;       // 1 / ε
};

} // namespace kp
