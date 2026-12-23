#pragma once
// Опора и трение островка одной системой — подпространственное решение после проходов (PGS-SM: Silcowitz, Niebe, Erleben 2010).
// Нормали островка решает прямой метод (IslandNormals), трение — проход по парам, и лёгкое тело, зажатое под тяжёлым, такое трение не
// держит: у кубика в килограмм под тонной верх столбика ходил на 9 см от тяги в десять раз слабее трения покоя (gpu-tug). То же у
// решателя SPOOK с тем же разделением: бревно скользит в захвате (Enzenhöfer и др., VRIPHYS 2018).
// Стоящие площадки — равенства, скользящие держат силу на пределе; нормали при них ищет тот же спуск, что в точном шаге (ActiveSet).
// Предел — по опоре, найденной до этого решения, и внутри него только уменьшается (PGS-SM тоже держит пределы заданными на время прямого решения): по новой опоре
// он раскручивал бы сам себя — трение поднимает опору, опора предел, ×1,5 за круг.

#include <dynamics/event_driven/ContactSystem.h>
#include <dynamics/time_stepping/CentreFriction.h>

namespace kp {

class IslandGrip {
public:
    // Точка: линия нормали между телами задачи, приложенный импульс, Н·с, скорость сверх цели, м/с, плечо до центра площадки, м.
    struct Press {
        ContactSystem::Line line;
        Real impulse, excess, lever;
    };
    // Площадка пары тел: её точки — [begin, end) подряд; приложенные импульс и момент трения; скольжение в центре вдоль касательных, м/с,
    // и вокруг нормали, рад/с.
    struct Patch {
        size_t begin, end;
        CentreFriction::Frame at;
        Real coefficient;
        Vector2 rub, slip;
        Real twist, spin;
    };
    // Задача собрана по нынешним скоростям тел.
    IslandGrip(StepArray<Press>&& presses, StepArray<Patch>&& patches) : m_presses(std::move(presses)), m_patches(std::move(patches)) {}
    // Стоящие площадки скользят: проходам трения верить нельзя.
    bool slides() const;
    // bodies — тела задачи с нынешней ориентацией, iterations — решений системы, не больше (ноль — без предела); дальше — импульсы ответа.
    void solve(Span<Body> bodies, int iterations);
    Real impulse(size_t press) const { return m_force[press]; }
    const Patch& patch(size_t p) const { return m_patches[p]; }
    Vector2 rub(size_t p) const { return {m_force[frictionOf(p)], m_force[frictionOf(p) + 1]}; }
    Real twist(size_t p) const { return m_force[frictionOf(p) + 2]; }

private:
    // Предел трения площадки — сила, Н·с, и момент вокруг нормали, Н·м·с; turns — сколько раз она вернулась от скольжения к покою.
    struct Bound {
        Real force = 0, moment = 0;
        int turns = 0;
    };
    // Линии: все нормали, затем по три на площадку — две касательные и поворот вокруг нормали.
    size_t frictionOf(size_t p) const { return m_presses.size() + 3 * p; }
    void build(Span<Body> bodies);
    void solveHeld(Span<Body> bodies, int iterations);
    bool regroup(size_t p);
    bool cross(Bound& bound, size_t first, size_t last, Real most);
    bool lower(size_t p);
    void clamp(size_t p);
    Bound carry(size_t p, const StepArray<Real>& force) const;
    Real speedOf(size_t line) const;

    StepArray<Press> m_presses;
    StepArray<Patch> m_patches;
    StepArray<Bound> m_bounds;
    ContactSystem m_system;
    StepArray<Real> m_before, m_free, m_force; // импульс до решения; скорость вдоль линии без искомых сил; ответ
    StepArray<char> m_pressing, m_unknown;     // давит ли точка; ищется ли сила линии: у скользящей она задана
    int m_spent = 0;
};

} // namespace kp
