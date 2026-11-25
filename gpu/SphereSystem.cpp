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
    : device_(kKernelsFloatPtx), settings_(settings), count_(int(positions.size() / 3)), cell_(2 * settings.radius) {
    nx_ = int(std::ceil((settings.boxHigh[0] - settings.boxLow[0]) / cell_)), ny_ = int(std::ceil((settings.boxHigh[1] - settings.boxLow[1]) / cell_));
    nz_ = int(std::ceil((settings.boxHigh[2] - settings.boxLow[2]) / cell_)), cells_ = nx_ * ny_ * nz_, blocks_ = (cells_ + kScanBlock - 1) / kScanBlock;
    const size_t floats = positions.size(), n = size_t(count_), cells = size_t(cells_);
    x_ = make<float>(floats), previous_ = make<float>(floats), velocity_ = make<float>(floats);
    x2_ = make<float>(floats), previous2_ = make<float>(floats), velocity2_ = make<float>(floats);
    cellCount_ = make<int>(cells), fill_ = make<int>(cells), start_ = make<int>(cells), blockSums_ = make<int>(size_t(blocks_));
    cellOf_ = make<int>(n), order_ = make<int>(n), deep_ = make<int>(1), broken_ = make<int>(1), deepest_ = make<unsigned>(1);
    x_->upload(positions), velocity_->upload(std::vector<float>(floats, 0.0f));
}

// Начало каждой ячейки в переставленном массиве — префиксная сумма её счёта.
void SphereSystem::scan() {
    void* blocks[] = {cellCount_->argument(), start_->argument(), blockSums_->argument(), &cells_};
    device_.launch(device_.function("sphereScanBlocks"), cells_, blocks, kScanBlock);
    void* sums[] = {blockSums_->argument(), &blocks_};
    device_.launch(device_.function("sphereScanSums"), 1, sums, 1);
    void* offsets[] = {start_->argument(), blockSums_->argument(), &cells_};
    device_.launch(device_.function("sphereAddOffsets"), cells_, offsets, 256);
}

// Шары — в память по ячейкам: счёт, начала, раздача мест, порядок в ячейке, перестановка позиций и скоростей.
void SphereSystem::sortByCell() {
    Float3 lower{settings_.boxLow[0], settings_.boxLow[1], settings_.boxLow[2]};
    void* clear[] = {cellCount_->argument(), fill_->argument(), &cells_};
    device_.launch(device_.function("sphereClear"), cells_, clear, 256);
    void* count[] = {x_->argument(), &count_, &lower, &cell_, &nx_, &ny_, &nz_, cellCount_->argument(), cellOf_->argument()};
    device_.launch(device_.function("sphereCount"), count_, count, 256);
    scan();
    void* scatter[] = {cellOf_->argument(), start_->argument(), fill_->argument(), order_->argument(), &count_};
    device_.launch(device_.function("sphereScatter"), count_, scatter, 256);
    void* sort[] = {start_->argument(), cellCount_->argument(), order_->argument(), &cells_};
    device_.launch(device_.function("sphereSortRanges"), cells_, sort, 256);
    void* gather[] = {order_->argument(), x_->argument(), previous_->argument(), velocity_->argument(), x2_->argument(), previous2_->argument(),
                      velocity2_->argument(), &count_};
    device_.launch(device_.function("sphereGather"), count_, gather, 256);
    std::swap(x_, x2_), std::swap(previous_, previous2_), std::swap(velocity_, velocity2_);
}

void SphereSystem::substep(float h) {
    Float3 gravity{settings_.gravity[0], settings_.gravity[1], settings_.gravity[2]}, lower{settings_.boxLow[0], settings_.boxLow[1], settings_.boxLow[2]};
    Float3 low = lower, high{settings_.boxHigh[0], settings_.boxHigh[1], settings_.boxHigh[2]};
    void* predict[] = {x_->argument(), previous_->argument(), velocity_->argument(), &count_, &gravity, &h};
    device_.launch(device_.function("spherePredict"), count_, predict, 256);
    sortByCell();
    const Function solve = device_.function("sphereSolveCells");
    const int threads = ((nx_ + 2) / 3) * ((ny_ + 2) / 3) * ((nz_ + 2) / 3);
    for (int k = 0; k < settings_.iterations; ++k)
        for (int color = 0; color < 27; ++color) {
            void* args[] = {x_->argument(), &lower, &cell_, &nx_, &ny_, &nz_, start_->argument(), cellCount_->argument(), &color, &settings_.radius, &low, &high,
                            &settings_.omega, &settings_.stacking, &settings_.average};
            device_.launch(solve, threads, args, 128);
        }
    void* update[] = {x_->argument(), previous_->argument(), velocity_->argument(), &count_, &h, &settings_.damping};
    device_.launch(device_.function("sphereUpdate"), count_, update, 256);
}

void SphereSystem::step(float dt) {
    for (int s = 0; s < settings_.substeps; ++s) substep(dt / float(settings_.substeps));
}

std::vector<float> SphereSystem::positions() const {
    std::vector<float> out;
    x_->download(out);
    return out;
}

float SphereSystem::deepestOverlap(float tolerance, int& deep, int& broken) {
    sortByCell();
    Float3 lower{settings_.boxLow[0], settings_.boxLow[1], settings_.boxLow[2]};
    deepest_->upload(std::vector<unsigned>{0}), deep_->upload(std::vector<int>{0}), broken_->upload(std::vector<int>{0});
    void* args[] = {x_->argument(), &count_, &lower, &cell_, &nx_, &ny_, &nz_, start_->argument(), cellCount_->argument(), &settings_.radius, &tolerance,
                    deepest_->argument(), deep_->argument(), broken_->argument()};
    device_.launch(device_.function("sphereDeepest"), count_, args, 256);
    std::vector<unsigned> bits;
    std::vector<int> value;
    deepest_->download(bits), deep_->download(value), deep = value[0], broken_->download(value), broken = value[0];
    float depth;
    std::memcpy(&depth, bits.data(), sizeof(depth));
    return depth;
}

} // namespace kp::gpu
