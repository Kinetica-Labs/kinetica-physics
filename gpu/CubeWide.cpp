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
    : device_(device), prepare_(device.function("cubeWidePrepare")), place_(device.function("cubeWidePlace")), solve_(device.function("cubeWideSolve")),
      solveColors_(device.function("cubeWideSolveColors")), keep_(device.function("cubeWideKeep")), width_(width), packBytes_(packBytes), arrays_(arrays) {}

void CubeWide::prepare(const std::vector<int>& starts, const std::vector<int>& counts, const std::vector<int>& groupStarts, const std::vector<int>& groupCounts,
                       const std::vector<int>& big, int overflow, const void* step) {
    base_.assign(counts.size(), -1), total_ = 0;
    for (size_t c = 0; c < counts.size(); ++c)
        if (big[c] > 0 && int(c) != overflow) base_[c] = total_, total_ += 2 * packsOf(counts[c]); // пачки пар, за ними пачки пар групп
    if (size_t(total_) > capacity_) {
        capacity_ = size_t(total_) + size_t(total_) / 2;
        packs_ = std::make_unique<DeviceArray<std::uint8_t>>(device_, capacity_ * size_t(packBytes_) + kPackAlignment);
    }
    WideArrays& a = arrays_;
    for (size_t c = 0; c < counts.size(); ++c) {
        if (base_[c] < 0) continue;
        int first = starts[c], count = counts[c], packBase = base_[c];
        void* args[] = {a.rigid, a.colored, a.coloredExtra, a.inIsland, a.chain, &first, &count, packs_->argument(), &packBase, const_cast<void*>(step)};
        device_.launch(prepare_, packsOf(count), args, kBlock);
    }
    uploadRuns(starts, counts, groupStarts, groupCounts), posesMoved();
}

void CubeWide::placeNow() {
    if (!stale_) return;
    void* args[] = {packs_->argument(), &total_};
    device_.launch(place_, total_, args, kBlock), stale_ = false;
}

bool CubeWide::solve(size_t color, int first, int count, int phase, const void* step) {
    if (!has(color)) return false;
    placeNow();
    int packBase = base_[color];
    WideArrays& a = arrays_;
    void* args[] = {a.rigid, a.colored, a.coloredExtra, a.inIsland, a.chain, a.change, &first, &count, packs_->argument(), &packBase, &phase, const_cast<void*>(step)};
    device_.launch(solve_, packsOf(count), args, kBlock);
    return true;
}

// Строки запуска solveColors — цвета с пачками по порядку и строка-ограничитель — на карту, раз за кадр: фазы и подшаги кадра
// решают одни и те же цвета.
void CubeWide::uploadRuns(const std::vector<int>& starts, const std::vector<int>& counts, const std::vector<int>& groupStarts, const std::vector<int>& groupCounts) {
    constexpr size_t kSpare = 32; // запас строк в массиве запуска
    runs_.clear(), chunks_ = 0;
    for (size_t c = 0; c < base_.size(); ++c)
        if (base_[c] >= 0)
            runs_.push_back({starts[c], counts[c], base_[c], chunks_, groupStarts[c], groupCounts[c]}), chunks_ += (packsOf(counts[c]) + kWideChunk - 1) / kWideChunk;
    runs_.push_back({0, 0, 0, chunks_, 0, 0});
    if (!runArray_ || runArray_->bytes() < runs_.size() * sizeof(WideRun)) runArray_ = std::make_unique<DeviceArray<WideRun>>(device_, runs_.size() + kSpare);
    runArray_->upload(runs_, runs_.size());
    if (const size_t counters = size_t(kCounterStride) * (runs_.size() + 1); zeros_.size() < counters)
        zeros_.assign(counters + kCounterStride * kSpare, 0), claims_ = std::make_unique<DeviceArray<int>>(device_, zeros_.size());
}

void CubeWide::solveColors(int phase, const void* step) {
    if (total_ == 0) return;
    claims_->upload(zeros_, size_t(kCounterStride) * (runs_.size() + 1)); // счётчик кусков и готовые куски цветов — с нуля
    int runCount = int(runs_.size()) - 1, fresh = stale_;
    stale_ = false;
    WideArrays& a = arrays_;
    void* args[] = {a.rigid, a.colored, a.coloredExtra, a.inIsland, a.chain, a.change, a.groupSlots, packs_->argument(), runArray_->argument(), &runCount, claims_->argument(), &phase,
                    const_cast<void*>(step), &fresh};
    device_.launch(solveColors_, std::min(chunks_, device_.multiprocessors()), args, 1);
}

void CubeWide::keep() {
    if (total_ == 0) return;
    void* args[] = {arrays_.colored, packs_->argument(), &total_};
    device_.launch(keep_, total_, args, kBlock);
}

} // namespace kp::gpu
