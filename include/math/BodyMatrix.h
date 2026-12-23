#pragma once
// Симметричная положительно определённая матрица из блоков 6 × 6 — по блоку на тело и на пару связанных тел — и её разложение
// A = L D Lᵀ. Тела исключаются в порядке наименьшего числа соседей: у столбика, цепи и арки разложение не толще одного
// блока, и его цена растёт как число тел, а не как его куб. L каждого тела обращается заранее, поэтому подстановка — умножения блоков
// на столбец, без делений.

#include <math/RealLanes.h>
#include <math/StepMemory.h>

#include <cstdint>
#include <utility>

namespace kp {

class BodyMatrix {
public:
    // Скорость, импульс или строка матрицы: линейная и угловая части, у каждой четвёртое число пустое.
    struct Twist {
        Lanes linear{}, angular{};
    };
    struct Block {
        Twist rows[6]; // три линейные и три угловые строки
    };
    using Pairs = StepArray<std::pair<int, int>>;

    // Новая матрица на прежней памяти; links — пары связанных тел, одна пара — один раз.
    void build(int bodies, const Pairs& links);

    void clear(); // блоки пар — нулевые; диагональ ставит вызывающий
    // Блок тела: левая нижняя четверть не читается — матрица симметрична.
    Block& diagonal(int body) { return m_diagonal[size_t(m_place[size_t(body)])]; }
    // Блок пары: строки — тела first, если firstIsRow, иначе — second.
    Block& link(size_t link) { return m_blocks[m_links[link].block]; }
    bool firstIsRow(size_t link) const { return !m_links[link].turned; }
    void factor();
    // A x = b на месте, x — по телам.
    void solve(StepArray<Twist>& x) const;
    // Умножений блоков в одном разложении: его цена, известная заранее.
    size_t products() const { return m_updates.size() + 2 * m_columns.size(); }

private:
    // Строка разложения: блоки правее диагонали [begin, end), m_columns — их места в порядке исключения.
    struct Row {
        size_t begin = 0, end = 0, updates = 0;
    };
    struct Link {
        size_t block = 0;
        bool turned = false;
    };
    void eliminate(int bodies, const Pairs& links);
    size_t blockAt(int row, int column) const;

    StepArray<int> m_order, m_place; // тело на месте k и место тела
    StepArray<Row> m_rows;
    StepArray<int> m_columns;
    StepArray<Block> m_diagonal, m_blocks, m_scaled; // блоки тел, после factor — V = L⁻¹ тела; блоки пар A, после — W = V A; S = D⁻¹ W
    StepArray<Twist> m_pivots;                       // D⁻¹
    StepArray<Link> m_links;
    StepArray<size_t> m_updates; // куда вычитается произведение блоков p < q каждой строки, подряд
};

} // namespace kp
