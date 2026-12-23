#pragma once
// Опора и трение островка быстрого шага одной системой: задача IslandGrip из контактов островка и её ответ — обратно в контакты и тела.

#include <dynamics/time_stepping/IslandGrip.h>
#include <dynamics/time_stepping/SoftContact.h>

namespace kp {

class SoftGrip {
public:
    // Точка: номер контакта и точки, места тел в задаче, скорость вдоль нормали сверх цели, м/с.
    struct Row {
        size_t contact, point;
        int a, b;
        Real excess;
    };
    // rows — точки по порядку контактов; ссылки должны жить, пока жив SoftGrip. since — сколько секунд прошло с середины подшага,
    // чьи скорости решаются: до сдвига тел — минус полподшага, после — плюс.
    SoftGrip(StepArray<SoftContact>& contacts, StepArray<SolverBody>& states, const StepArray<Row>& rows, Real since)
        : m_contacts(contacts), m_states(states), m_rows(rows), m_grip(gather(contacts, states, rows, since)) {}
    bool slides() const { return m_grip.slides(); }
    void solve(Span<Body> bodies, int iterations);

private:
    static IslandGrip gather(const StepArray<SoftContact>& contacts, const StepArray<SolverBody>& states, const StepArray<Row>& rows, Real since);
    static IslandGrip::Patch patchOf(const SoftContact& contact, const StepArray<SolverBody>& states, size_t place, Real since);

    StepArray<SoftContact>& m_contacts;
    StepArray<SolverBody>& m_states;
    const StepArray<Row>& m_rows;
    IslandGrip m_grip;
};

} // namespace kp
