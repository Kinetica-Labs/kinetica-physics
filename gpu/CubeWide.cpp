#include "CubeWide.h"

#include <algorithm>

namespace kp::gpu {

namespace {
constexpr size_t kPackAlignment = 64; // packsOf в WidePairs.h выравнивает начало массива пачек — запас под сдвиг
// Нитей в блоке: потоки пула делят запуск по блокам, а пачек в kWide раз меньше, чем пар — крупный блок оставил бы потоки без
// работы.
constexpr int kBlock = 16;
} // namespace

CubeWide::CubeWide(const Device& device, int width, int packBytes, WideArrays arrays)
    : m_device(device), m_prepare(device.function("cubeWidePrepare")), m_place(device.function("cubeWidePlace")), m_solve(device.function("cubeWideSolve")),
      m_solveColors(device.function("cubeWideSolveColors")), m_keep(device.function("cubeWideKeep")), m_width(width), m_packBytes(packBytes), m_arrays(arrays) {}

void CubeWide::prepare(const std::vector<int>& starts, const std::vector<int>& counts, const std::vector<int>& groupStarts, const std::vector<int>& groupCounts,
                       const std::vector<int>& big, int overflow, const void* step) {
    m_base.assign(counts.size(), -1), m_total = 0;
    for (size_t c = 0; c < counts.size(); ++c)
        if (big[c] > 0 && int(c) != overflow) m_base[c] = m_total, m_total += 2 * packsOf(counts[c]); // пачки пар, за ними пачки пар групп
    if (size_t(m_total) > m_capacity) {
        m_capacity = size_t(m_total) + size_t(m_total) / 2;
        m_packs = std::make_unique<DeviceArray<std::uint8_t>>(m_device, m_capacity * size_t(m_packBytes) + kPackAlignment);
    }
    WideArrays& a = m_arrays;
    for (size_t c = 0; c < counts.size(); ++c) {
        if (m_base[c] < 0) continue;
        int first = starts[c], count = counts[c], packBase = m_base[c];
        void* args[] = {a.rigid, a.colored, a.coloredExtra, a.inIsland, a.chain, &first, &count, m_packs->argument(), &packBase, const_cast<void*>(step)};
        m_device.launch(m_prepare, packsOf(count), args, kBlock);
    }
    uploadRuns(starts, counts, groupStarts, groupCounts), posesMoved();
}

void CubeWide::placeNow() {
    if (!m_stale) return;
    void* args[] = {m_packs->argument(), &m_total};
    m_device.launch(m_place, m_total, args, kBlock), m_stale = false;
}

bool CubeWide::solve(size_t color, int first, int count, int phase, const void* step) {
    if (!has(color)) return false;
    placeNow();
    int packBase = m_base[color];
    WideArrays& a = m_arrays;
    void* args[] = {a.rigid, a.colored, a.coloredExtra, a.inIsland, a.chain, a.change, &first, &count, m_packs->argument(), &packBase, &phase, const_cast<void*>(step)};
    m_device.launch(m_solve, packsOf(count), args, kBlock);
    return true;
}

// Строки запуска solveColors — цвета с пачками по порядку и строка-ограничитель — на карту, раз за кадр: фазы и подшаги кадра
// решают одни и те же цвета.
void CubeWide::uploadRuns(const std::vector<int>& starts, const std::vector<int>& counts, const std::vector<int>& groupStarts, const std::vector<int>& groupCounts) {
    constexpr size_t kSpare = 32; // запас строк в массиве запуска
    m_runs.clear(), m_chunks = 0;
    for (size_t c = 0; c < m_base.size(); ++c)
        if (m_base[c] >= 0)
            m_runs.push_back({starts[c], counts[c], m_base[c], m_chunks, groupStarts[c], groupCounts[c]}), m_chunks += (packsOf(counts[c]) + kWideChunk - 1) / kWideChunk;
    m_runs.push_back({0, 0, 0, m_chunks, 0, 0});
    if (!m_runArray || m_runArray->bytes() < m_runs.size() * sizeof(WideRun)) m_runArray = std::make_unique<DeviceArray<WideRun>>(m_device, m_runs.size() + kSpare);
    m_runArray->upload(m_runs, m_runs.size());
    if (const size_t counters = size_t(kCounterStride) * (m_runs.size() + 1); m_zeros.size() < counters)
        m_zeros.assign(counters + kCounterStride * kSpare, 0), m_claims = std::make_unique<DeviceArray<int>>(m_device, m_zeros.size());
}

void CubeWide::solveColors(int phase, const void* step) {
    if (m_total == 0) return;
    m_claims->upload(m_zeros, size_t(kCounterStride) * (m_runs.size() + 1)); // счётчик кусков и готовые куски цветов — с нуля
    int runCount = int(m_runs.size()) - 1, fresh = m_stale;
    m_stale = false;
    WideArrays& a = m_arrays;
    void* args[] = {a.rigid, a.colored, a.coloredExtra, a.inIsland, a.chain, a.change, a.groupSlots, m_packs->argument(), m_runArray->argument(), &runCount, m_claims->argument(), &phase,
                    const_cast<void*>(step), &fresh};
    m_device.launch(m_solveColors, std::min(m_chunks, m_device.multiprocessors()), args, 1);
}

void CubeWide::keep() {
    if (m_total == 0) return;
    void* args[] = {m_arrays.colored, m_packs->argument(), &m_total};
    m_device.launch(m_keep, m_total, args, kBlock);
}

} // namespace kp::gpu
