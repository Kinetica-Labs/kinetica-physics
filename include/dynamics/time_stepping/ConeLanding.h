#pragma once
// Кто на кого сядет за толчок — догадка до решения (ConeSolver::hold). Проход идёт от опоры вверх, и опора в нём — бесконечной массы (shock
// propagation, Guendelman и др. 2003): у тела, которое догнало остановленное, гасится скорость сближения, и о него остановятся следующие.
// Поправкой скоростей такой проход быть не может: моментов он не передаёт, и стопки от него падают. Здесь он только отмечает точки, которые
// будут держать; скорости и импульсы найдёт решение. Без догадки каждый куб падающего столбика — отдельный прыжок Ньютона.

#include <dynamics/time_stepping/ConeSystem.h>

namespace kp {

class ConeLanding {
public:
    explicit ConeLanding(ConeSystem& system) : m_system(system) {}
    // Толчок в долю подшага share; gained — скорость, которую дают телу за подшаг внешние силы, м/с.
    void foresee(Real share, Real gained);

private:
    using Twist = ConeSystem::Twist;

    void start(Real share);
    bool lands(Real speed) const;
    bool reach(size_t patch, const Lanes& touch);
    Lanes closing(size_t patch, const StepArray<Twist>& ofA, const StepArray<Twist>& ofB) const;

    ConeSystem& m_system;
    StepArray<Twist> m_before, m_after; // по телам: скорости до остановки и после неё
    StepArray<char> m_known;            // по телам: проход до него дошёл
};

} // namespace kp
