#pragma once
// Система сочленений, у которой ошибка меряется в одной позе, а импульс приложен в другой: J(конец) M⁻¹ J(середина)ᵀ.
// Она несимметрична; строение то же, что у LinkageMatrix, разложение — L U по блокам.

#include "LinkageMatrix.hpp"

namespace kp {

class TurnedLinkageMatrix {
public:
    explicit TurnedLinkageMatrix(const LinkageMatrix& pattern);

    LinkageBlock& diagonal(int joint) { return m_diagonal[size_t(joint)]; }
    LinkageBlock& below(int row, int column) { return m_below[m_pattern.blockIndex(row, column)]; }
    // Блок над диагональю, зеркальный below(row, column).
    LinkageBlock& above(int row, int column) { return m_above[m_pattern.blockIndex(row, column)]; }
    void factorize();
    // Решение системы с правой частью values — на её же месте.
    void solve(StepArray<LinkageRow>& values) const;

private:
    void eliminate(size_t column);

    const LinkageMatrix& m_pattern;
    StepArray<LinkageBlock> m_diagonal; // после разложения — обратные блоки
    StepArray<LinkageBlock> m_below, m_above;
};

} // namespace kp
