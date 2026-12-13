#include "SphereSystem.h"

#include <cmath>
#include <cstring>

extern const char kKernelsFloatPtx[];

namespace kp::gpu {
namespace {

constexpr int kScanBlock = 1024; // как в Kernels.cu

struct Float3 {
    float x, y, z;
};

} // namespace

SphereSystem::SphereSystem(const std::vector<float>& positions, const Settings& settings)
    : m_device(kKernelsFloatPtx), m_settings(settings), m_count(int(positions.size() / 3)), m_cell(2 * settings.radius) {
    m_nx = int(std::ceil((settings.boxHigh[0] - settings.boxLow[0]) / m_cell)), m_ny = int(std::ceil((settings.boxHigh[1] - settings.boxLow[1]) / m_cell));
    m_nz = int(std::ceil((settings.boxHigh[2] - settings.boxLow[2]) / m_cell)), m_cells = m_nx * m_ny * m_nz, m_blocks = (m_cells + kScanBlock - 1) / kScanBlock;
    const size_t floats = positions.size(), n = size_t(m_count), cells = size_t(m_cells);
    m_x = make<float>(floats), m_previous = make<float>(floats), m_velocity = make<float>(floats);
    m_x2 = make<float>(floats), m_previous2 = make<float>(floats), m_velocity2 = make<float>(floats);
    m_cellCount = make<int>(cells), m_fill = make<int>(cells), m_start = make<int>(cells), m_blockSums = make<int>(size_t(m_blocks));
    m_cellOf = make<int>(n), m_order = make<int>(n), m_deep = make<int>(1), m_broken = make<int>(1), m_deepest = make<unsigned>(1);
    m_x->upload(positions), m_velocity->upload(std::vector<float>(floats, 0.0f));
}

// Начало каждой ячейки в переставленном массиве — префиксная сумма её счёта.
void SphereSystem::scan() {
    void* blocks[] = {m_cellCount->argument(), m_start->argument(), m_blockSums->argument(), &m_cells};
    m_device.launch(m_device.function("gridScanBlocks"), m_cells, blocks, kScanBlock);
    void* sums[] = {m_blockSums->argument(), &m_blocks};
    m_device.launch(m_device.function("gridScanSums"), 1, sums, 1);
    void* offsets[] = {m_start->argument(), m_blockSums->argument(), &m_cells};
    m_device.launch(m_device.function("gridAddOffsets"), m_cells, offsets, 256);
}

// Шары — в память по ячейкам: счёт, начала, раздача мест, порядок в ячейке, перестановка позиций и скоростей.
void SphereSystem::sortByCell() {
    Float3 lower{m_settings.boxLow[0], m_settings.boxLow[1], m_settings.boxLow[2]};
    void* clear[] = {m_cellCount->argument(), m_fill->argument(), &m_cells};
    m_device.launch(m_device.function("gridClear"), m_cells, clear, 256);
    void* count[] = {m_x->argument(), &m_count, &lower, &m_cell, &m_nx, &m_ny, &m_nz, m_cellCount->argument(), m_cellOf->argument()};
    m_device.launch(m_device.function("gridCount"), m_count, count, 256);
    scan();
    void* scatter[] = {m_cellOf->argument(), m_start->argument(), m_fill->argument(), m_order->argument(), &m_count};
    m_device.launch(m_device.function("gridScatter"), m_count, scatter, 256);
    void* sort[] = {m_start->argument(), m_cellCount->argument(), m_order->argument(), &m_cells};
    m_device.launch(m_device.function("gridSortRanges"), m_cells, sort, 256);
    void* gather[] = {m_order->argument(), m_x->argument(), m_previous->argument(), m_velocity->argument(), m_x2->argument(), m_previous2->argument(),
                      m_velocity2->argument(), &m_count};
    m_device.launch(m_device.function("sphereGather"), m_count, gather, 256);
    std::swap(m_x, m_x2), std::swap(m_previous, m_previous2), std::swap(m_velocity, m_velocity2);
}

void SphereSystem::substep(float h) {
    Float3 gravity{m_settings.gravity[0], m_settings.gravity[1], m_settings.gravity[2]}, lower{m_settings.boxLow[0], m_settings.boxLow[1], m_settings.boxLow[2]};
    Float3 low = lower, high{m_settings.boxHigh[0], m_settings.boxHigh[1], m_settings.boxHigh[2]};
    void* predict[] = {m_x->argument(), m_previous->argument(), m_velocity->argument(), &m_count, &gravity, &h};
    m_device.launch(m_device.function("spherePredict"), m_count, predict, 256);
    sortByCell();
    const Function solve = m_device.function("sphereSolveCells");
    const int threads = ((m_nx + 2) / 3) * ((m_ny + 2) / 3) * ((m_nz + 2) / 3);
    for (int k = 0; k < m_settings.iterations; ++k)
        for (int color = 0; color < 27; ++color) {
            void* args[] = {m_x->argument(), &lower, &m_cell, &m_nx, &m_ny, &m_nz, m_start->argument(), m_cellCount->argument(), &color, &m_settings.radius, &low, &high,
                            &m_settings.omega, &m_settings.stacking, &m_settings.average};
            m_device.launch(solve, threads, args, 128);
        }
    void* update[] = {m_x->argument(), m_previous->argument(), m_velocity->argument(), &m_count, &h, &m_settings.damping};
    m_device.launch(m_device.function("sphereUpdate"), m_count, update, 256);
}

void SphereSystem::step(float dt) {
    for (int s = 0; s < m_settings.substeps; ++s) substep(dt / float(m_settings.substeps));
}

float SphereSystem::deepestOverlap(float tolerance, int& deep, int& broken) {
    sortByCell();
    Float3 lower{m_settings.boxLow[0], m_settings.boxLow[1], m_settings.boxLow[2]};
    m_deepest->upload(std::vector<unsigned>{0}), m_deep->upload(std::vector<int>{0}), m_broken->upload(std::vector<int>{0});
    void* args[] = {m_x->argument(), &m_count, &lower, &m_cell, &m_nx, &m_ny, &m_nz, m_start->argument(), m_cellCount->argument(), &m_settings.radius, &tolerance,
                    m_deepest->argument(), m_deep->argument(), m_broken->argument()};
    m_device.launch(m_device.function("sphereDeepest"), m_count, args, 256);
    std::vector<unsigned> bits;
    std::vector<int> value;
    m_deepest->download(bits), m_deep->download(value), deep = value[0], m_broken->download(value), broken = value[0];
    float depth;
    std::memcpy(&depth, bits.data(), sizeof(depth));
    return depth;
}

} // namespace kp::gpu
