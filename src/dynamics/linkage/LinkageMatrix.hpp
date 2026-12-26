#pragma once
// Система уравнений сочленений одной цепочки: симметричная положительная матрица из блоков 6 × 6, по строке блоков на
// сочленение. Блок (j, k) не нуль, только если у сочленений j и k общее подвижное тело. Решается разложением Холецкого
// L Lᵀ. Сочленения исключаются от концов к корню: у дерева тогда не появляется ни одного нового блока, и цена растёт
// как длина цепочки, а не как её куб (Featherstone 2008, гл. 8); у замкнутого контура новые блоки есть.

#include "memory/StepMemory.hpp"
#include "math/math_functions.hpp"

#include <array>
#include <utility>

namespace kp {

using LinkageRow = std::array<Real, 6>;
using LinkageBlock = std::array<LinkageRow, 6>;

// Добавка к диагонали, доля её самой. В замкнутом контуре часть уравнений повторяет другие (плоский четырёхзвенник на
// шарнирах), и матрица вырождена; добавка делит нагрузку между ними поровну. Меньше округления плеч во float (1e-7) она
// быть не может: иначе расхождение повторяющихся уравнений даёт большие импульсы. Ответ она почти не сдвигает: толчок
// решается несколько раз подряд.
constexpr Real kSharedLoad = Real(1e-6);

class LinkageMatrix {
public:
    // neighbours[j] — сочленения, у которых с j есть общее подвижное тело; номера — в порядке исключения.
    explicit LinkageMatrix(StepArray<StepArray<int>> neighbours);

    void clear();
    LinkageBlock& diagonal(int joint) { return m_diagonal[size_t(joint)]; }
    // Блок (row, column), row > column.
    LinkageBlock& below(int row, int column) { return m_below[blockIndex(row, column)]; }
    // Строение: место блока (row, column), номера строк блоков и границы блоков столбца.
    size_t blockIndex(int row, int column) const;
    size_t size() const { return m_diagonal.size(); }
    const StepArray<int>& rows() const { return m_rows; }
    std::pair<size_t, size_t> blocksOf(size_t column) const {
        return {size_t(m_columnStart[column]), size_t(m_columnStart[column + 1])};
    }
    void factorize();
    // Решение системы с правой частью values — на её же месте.
    void solve(StepArray<LinkageRow>& values) const;

private:
    void addFill(StepArray<StepArray<int>>& rows);

    StepArray<LinkageBlock> m_diagonal;
    StepArray<LinkageBlock> m_below; // блоки под диагональю по столбцам
    StepArray<int> m_rows;           // номера строк этих блоков, по возрастанию внутри столбца
    StepArray<int> m_columnStart;
};

} // namespace kp
