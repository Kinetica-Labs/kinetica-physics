#include "CubeWide.h"

#include <math/WorkerPool.h>

namespace kp::gpu {

namespace {
constexpr size_t kPackAlignment = 64; // packsOf в WidePairs.h выравнивает начало массива пачек — запас под сдвиг
// Нитей в блоке запуска: у процессора потоки пула делят запуск по блокам, а пачек в цвете в kWide раз меньше, чем пар (около 300
// у летящей кучи из 20 000 кубов). При блоке в 128 нитей цвет занимал 3 потока из 12 — кадр на 12 потоках был дольше, чем без
// пачек (118 против 97 мс).
constexpr int kBlock = 16;
} // namespace

CubeWide::CubeWide(const Device& device, int width, int packBytes)
    : device_(device), prepare_(device.function("cubeWidePrepare")), place_(device.function("cubeWidePlace")), solve_(device.function("cubeWideSolve")),
      solveColors_(device.function("cubeWideSolveColors")), keep_(device.function("cubeWideKeep")), width_(width), packBytes_(packBytes) {}

void CubeWide::prepare(void* rigid, void* colored, void* coloredExtra, void* inIsland, void* chain, const std::vector<int>& starts, const std::vector<int>& counts,
                       const std::vector<int>& big, int overflow, const void* step) {
    base_.assign(counts.size(), -1), total_ = 0;
    for (size_t c = 0; c < counts.size(); ++c)
        if (big[c] > 0 && int(c) != overflow) base_[c] = total_, total_ += (counts[c] + width_ - 1) / width_;
    if (size_t(total_) > capacity_) {
        capacity_ = size_t(total_) + size_t(total_) / 2;
        packs_ = std::make_unique<DeviceArray<std::uint8_t>>(device_, capacity_ * size_t(packBytes_) + kPackAlignment);
    }
    for (size_t c = 0; c < counts.size(); ++c) {
        if (base_[c] < 0) continue;
        int first = starts[c], count = counts[c], packBase = base_[c];
        void* args[] = {rigid, colored, coloredExtra, inIsland, chain, &first, &count, packs_->argument(), &packBase, const_cast<void*>(step)};
        device_.launch(prepare_, (count + width_ - 1) / width_, args, kBlock);
    }
}

void CubeWide::place() { stale_ = total_ > 0; }

void CubeWide::placeNow() {
    if (!stale_) return;
    void* args[] = {packs_->argument(), &total_};
    device_.launch(place_, total_, args, kBlock), stale_ = false;
}

bool CubeWide::solve(size_t color, void* rigid, void* colored, void* coloredExtra, void* inIsland, void* chain, void* change, int first, int count, int phase,
                     const void* step) {
    if (color >= base_.size() || base_[color] < 0) return false;
    placeNow();
    int packBase = base_[color];
    void* args[] = {rigid, colored, coloredExtra, inIsland, chain, change, &first, &count, packs_->argument(), &packBase, &phase, const_cast<void*>(step)};
    device_.launch(solve_, (count + width_ - 1) / width_, args, kBlock);
    return true;
}

void CubeWide::solveColors(const std::vector<int>& colors, const std::vector<int>& starts, const std::vector<int>& counts, void* rigid, void* colored,
                           void* coloredExtra, void* inIsland, void* chain, void* change, int phase, const void* step) {
    constexpr int kChunk = 32; // запас мест в массивах запуска
    runs_.clear();
    int chunks = 0, packs = 0;
    for (const int c : colors) {
        packs += (counts[size_t(c)] + width_ - 1) / width_;
        runs_.insert(runs_.end(), {starts[size_t(c)], counts[size_t(c)], base_[size_t(c)], chunks});
        chunks += (counts[size_t(c)] + 4 * width_ - 1) / (4 * width_); // кусок — 4 пачки (kWideChunk в CubeKernels.cu)
    }
    runs_.insert(runs_.end(), {0, 0, 0, chunks});
    if (!runArray_ || runArray_->bytes() < runs_.size() * sizeof(int)) runArray_ = std::make_unique<DeviceArray<int>>(device_, runs_.size() + kChunk);
    if (zeros_.size() < colors.size() + 1) zeros_.assign(colors.size() + kChunk, 0), claims_ = std::make_unique<DeviceArray<int>>(device_, zeros_.size());
    runArray_->upload(runs_, runs_.size()), claims_->upload(zeros_, colors.size() + 1);
    if (packs != total_) placeNow(); // запуск размещает только свои пачки — остальным нужен отдельный проход
    int runCount = int(colors.size()), fresh = stale_;
    stale_ = false;
    void* args[] = {rigid, colored, coloredExtra, inIsland, chain, change, packs_->argument(), runArray_->argument(), &runCount, claims_->argument(), &phase,
                    const_cast<void*>(step), &fresh};
    device_.launch(solveColors_, std::min(chunks, WorkerPool::shared().threads()), args, 1);
}

void CubeWide::keep(void* colored) {
    if (total_ == 0) return;
    void* args[] = {colored, packs_->argument(), &total_};
    device_.launch(keep_, total_, args, kBlock);
}

} // namespace kp::gpu
