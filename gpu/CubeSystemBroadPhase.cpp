// Шаг 1 кадра массового режима — пары кусков: сетки кадра по брускам кусков, порядок кусков по ячейкам, счёт и запись пар. Ядра —
// kernels/CubeBroadPhase.cu.

#include "CubeSystemMemory.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace kp::gpu {

// Память шага. Ячеек — на обе сетки кадра, каждая не больше сетки с наименьшей ячейкой (fitGrid); куски — по подвижным; пары — по
// местам, два номера кусков на пару. Номера пар тел обоих кадров — пустые: в первом кадре у тел прошлых пар нет.
CubeSystem::Buffers::Broad::Broad(const Device& d, const ConstantsF& k, int dynamicPieces, int capacity)
    : cellCount(d, 2 * size_t(k.nx * k.ny * k.nz)), fill(d, cellCount.bytes() / sizeof(int)), start(d, fill.bytes() / sizeof(int)),
      cellOf(d, size_t(dynamicPieces)), order(d, size_t(dynamicPieces)), cellRecords(d, 8 * size_t(dynamicPieces)), reach(d, 2),
      pairsOf(d, size_t(dynamicPieces)), pairStart(d, size_t(dynamicPieces)), pairs(d, 2 * size_t(capacity)),
      neighbours(d, kFoundPairs * size_t(dynamicPieces)), firstPair{{d, size_t(dynamicPieces)}, {d, size_t(dynamicPieces)}},
      pairCount{{d, size_t(dynamicPieces)}, {d, size_t(dynamicPieces)}}, live(d, 1) {
    for (DeviceArray<int>* empty : {&pairCount[0], &pairCount[1], &firstPair[0], &firstPair[1]}) empty->upload(std::vector<int>(size_t(dynamicPieces), 0));
    live.upload({0});
}

void CubeSystem::Buffers::Broad::grow(size_t capacity) { pairs.grow(2 * capacity); }

// Сетки кадра по брускам подвижных кусков (reach после cubePieceExtent: наибольший брусок и наибольший без пути за кадр). Кусок,
// чей брусок раздут путём больше чем на четверть, — крупный: крупные куски — в своей сетке с ячейкой в два наибольших бруска,
// остальные — в мелкой с ячейкой в два наибольших бруска обычных кусков. Одна сетка с ячейкой по самому быстрому куску клала в
// ячейку летящей кучи десятки кубов — около тысячи кандидатов в пары на кусок. Сетки в метрах те же, ячеек вдоль осей не больше,
// чем при наименьшей ячейке; ячейки крупной нумеруются после ячеек мелкой.
void CubeSystem::fitGrid() {
    Buffers& b = *m_buffers;
    ConstantsF& k = b.constants;
    std::vector<unsigned> bits;
    b.broad.reach.download(bits);
    float widest, plain;
    std::memcpy(&widest, &bits[0], sizeof(widest)), std::memcpy(&plain, &bits[1], sizeof(plain));
    k.split = 1.25f * plain;
    k.cell = std::max(2 * std::min(widest, k.split), m_smallestCell), k.cellLarge = std::max(2 * widest, m_smallestCell);
    const auto along = [&](float cell, int* n) {
        for (int a = 0; a < 3; ++a) n[a] = std::min(m_gridCells[a], int(std::ceil(float(m_gridCells[a]) * m_smallestCell / cell)));
        return n[0] * n[1] * n[2];
    };
    int small[3], large[3] = {0, 0, 0};
    const int smallCells = along(k.cell, small), largeCells = widest > k.split ? along(k.cellLarge, large) : 0;
    k.nx = small[0], k.ny = small[1], k.nz = small[2], k.nxLarge = large[0], k.nyLarge = large[1], k.nzLarge = large[2];
    m_cells = smallCells + largeCells;
}

// Порядок подвижных кусков по ячейкам: счёт, начала, раздача мест, порядок в ячейке — по номеру куска.
void CubeSystem::sortByCell() {
    Buffers& b = *m_buffers;
    ConstantsF& k = b.constants;
    void* clear[] = {b.broad.cellCount.argument(), b.broad.fill.argument(), &m_cells};
    m_device.launch(m_kernels->gridClear, m_cells, clear, 256);
    void* count[] = {&b.rigid, &k, b.broad.cellCount.argument(), b.broad.cellOf.argument()};
    m_device.launch(m_kernels->gridCount, m_dynamicPieces, count, 256);
    scan(b.broad.cellCount.argument(), b.broad.start.argument(), m_cells);
    void* scatter[] = {b.broad.cellOf.argument(), b.broad.start.argument(), b.broad.fill.argument(), b.broad.order.argument(), &m_dynamicPieces};
    m_device.launch(m_kernels->gridScatter, m_dynamicPieces, scatter, 256);
    void* sort[] = {b.broad.start.argument(), b.broad.cellCount.argument(), b.broad.order.argument(), &m_cells};
    m_device.launch(m_kernels->gridSortRanges, m_cells, sort, 256);
    void* records[] = {&b.rigid, b.broad.order.argument(), b.broad.cellRecords.argument()};
    m_device.launch(m_kernels->cellRecords, m_dynamicPieces, records, 256);
}

// Пары кусков: число у каждого подвижного куска и места префиксной суммой. Ответ — живой ли кадр (cubePairCount): есть пара, где
// хоть одно тело не стоит, или тронуто спящее тело; без сна стоят только неподвижные тела, и кадр жив всегда.
bool CubeSystem::countPairs() {
    Buffers& b = *m_buffers;
    void* count[] = {&b.rigid, &b.constants, b.broad.start.argument(), b.broad.cellCount.argument(), b.broad.cellRecords.argument(), b.broad.pairsOf.argument(),
                     b.broad.neighbours.argument(), &m_frame, b.broad.live.argument()};
    m_device.launch(m_kernels->pairCount, m_dynamicPieces, count);
    scan(b.broad.pairsOf.argument(), b.broad.pairStart.argument(), m_dynamicPieces);
    // Пар кадра больше мест — места растут с запасом в половину до записи пар: ни одна пара не теряется, а память — по числу пар
    // сцены, а не по худшему случаю на тело (12 мест на куб дождя из 500 000 не помещались в 6 ГБ карты при 3–4 парах на куб).
    if (const int wanted = b.broad.pairStart.at(size_t(m_dynamicPieces - 1)) + b.broad.pairsOf.at(size_t(m_dynamicPieces - 1)); wanted > m_capacity)
        m_capacity = wanted + wanted / 2, b.growPairs(size_t(m_capacity));
    if (!m_sleep) return true;
    std::vector<int> live;
    b.broad.live.download(live);
    return live[0] == m_frame;
}

// Запись пар на их места.
void CubeSystem::writePairs() {
    Buffers& b = *m_buffers;
    void* write[] = {&b.rigid, &b.constants, b.broad.start.argument(), b.broad.cellCount.argument(), b.broad.cellRecords.argument(), b.broad.pairsOf.argument(),
                     b.broad.neighbours.argument(), b.broad.pairStart.argument(), &m_capacity, b.broad.pairs.argument(), b.broad.firstPair[b.current].argument(),
                     b.broad.pairCount[b.current].argument()};
    m_device.launch(m_kernels->pairWrite, m_dynamicPieces, write);
    void* sort[] = {&b.rigid, b.broad.pairs.argument(), b.broad.firstPair[b.current].argument(), b.broad.pairCount[b.current].argument()};
    m_device.launch(m_kernels->sortPairs, m_dynamicPieces, sort);
}

} // namespace kp::gpu
