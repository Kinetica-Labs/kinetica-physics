#pragma once
// Разложение Холецкого A = L Lᵀ симметричной положительно определённой матрицы, хранимое по профилю
// (как ProfileMatrix), которое не считается заново, когда у матрицы появляется или исчезает строка вместе
// со столбцом (Gill, Golub, Murray, Saunders, «Methods for modifying matrix factorizations», 1974).
//
// Новая последняя строка — одна подстановка L y = a по её профилю. Удаление строки p оставляет у строк
// ниже по лишнему элементу правее диагонали; они гасятся вращениями соседних столбцов (Гивенс), матрица
// L Lᵀ от вращений не меняется, а профиль строк не расширяется: левее профиля вращать нечего. Обе правки
// стоят порядка числа хранимых элементов L, разложение с нуля — те же добавления строк подряд. Только
// сложение, умножение, деление и корень.

#include "Tolerances.hpp"

#include "memory/StepMemory.hpp"
#include "math/math_functions.hpp"

#include <algorithm>

namespace kp {

class UpdatedCholesky {
public:
    int size() const { return int(m_first.size()); }
    // Сколько чисел хранит L: мера цены одной правки и одного решения.
    size_t stored() const { return m_values.size(); }
    void clear() {
        m_first.clear();
        m_start.clear();
        m_values.clear();
        m_skipped.clear();
    }
    // Место под матрицу до lines строк заранее: рост вставкой по одной
    // строке перевыделял массивы (ответ от этого не зависит).
    void reserve(size_t lines) {
        m_first.reserve(lines);
        m_start.reserve(lines);
        m_skipped.reserve(lines);
        m_values.reserve(std::min(lines * (lines + 1) / 2, lines * 12));
    }
    // Новая последняя строка матрицы: row[j − first] — её элемент в столбце j, first <= j < size(),
    // левее first — нули; diagonal — элемент на диагонали. Строка, линейно выражающаяся через прежние
    // (ведущий элемент не больше dependent · diagonal), пропускается, как в solveCholesky: её
    // неизвестная полагается нулём.
    void append(int first, const StepArray<Real>& row, Real diagonal, Real dependent = kDependentPivot);
    // Убирает строку и столбец position; строки ниже сдвигаются на одну вверх.
    void remove(int position);
    // b — правая часть, на выходе решение A x = b.
    void solve(StepArray<Real>& b) const;

private:
    StepArray<int> m_first;    // первый хранимый столбец каждой строки L
    StepArray<size_t> m_start; // где в m_values начинается строка
    StepArray<Real> m_values;  // строка i — её элементы от столбца m_first[i] до диагонали
    StepArray<char> m_skipped; // пропущенные строки
};

} // namespace kp
