#pragma once
// Разложение системы на наборе линий, которое идёт за набором: когда перебор (ActiveSet) вводит в
// набор линию или выводит её, разложение правится на эту линию, а не считается заново. Саму систему
// разложение не держит: оно переживает её и решает следующий подшаг стоящего островка (IslandNormals).

#include <math/StepMemory.h>
#include <math/UpdatedCholesky.h>
#include <dynamics/event_driven/ContactSystem.h>

namespace kp {

class SetFactor {
public:
    explicit SetFactor(size_t lines) : m_place(lines, lines) {
        m_factor.reserve(lines), m_lines.reserve(lines), m_leaving.reserve(lines), m_entering.reserve(lines), m_work.reserve(lines);
    }
    // Приводит разложение к набору member (по линиям system): вышедшие линии убираются, вошедшие добавляются.
    void follow(const ContactSystem& system, const StepArray<char>& member);
    // Силы линий набора при правой части −free; у остальных линий — ноль.
    void solve(const StepArray<Real>& free, StepArray<Real>& force);
    bool holds(size_t line) const { return m_place[line] != m_place.size(); }

private:
    void compare(const ContactSystem& system, const StepArray<char>& member);
    void append(const ContactSystem& system, size_t line);
    void remove(size_t place);

    UpdatedCholesky m_factor;
    StepArray<size_t> m_lines;              // линии набора в порядке разложения
    StepArray<size_t> m_place;              // место линии в разложении; lines.size() — не в наборе
    StepArray<size_t> m_leaving, m_entering; // места выходящих линий и номера входящих
    StepArray<Real> m_work;                 // строка матрицы и правая часть: массивы одного решения, без выделений в цикле
    size_t m_fresh = 0;                     // сколько чисел хранило разложение сразу после сборки с нуля
};

} // namespace kp
