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

CubeWide::CubeWide(const Device& device, int width, int packBytes, WideArrays arrays)
    : device_(device), prepare_(device.function("cubeWidePrepare")), place_(device.function("cubeWidePlace")), solve_(device.function("cubeWideSolve")),
      solveColors_(device.function("cubeWideSolveColors")), keep_(device.function("cubeWideKeep")), width_(width), packBytes_(packBytes), arrays_(arrays) {}

void CubeWide::prepare(const std::vector<int>& starts, const std::vector<int>& counts, const std::vector<int>& big, int overflow, const void* step) {
    base_.assign(counts.size(), -1), total_ = 0;
    for (size_t c = 0; c < counts.size(); ++c)
        if (big[c] > 0 && int(c) != overflow) base_[c] = total_, total_ += packsOf(counts[c]);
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
}

void CubeWide::place() { stale_ = total_ > 0; }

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

// Строки запуска solveColors (первая пара, пар, первая пачка, первый кусок на цвет и строка-ограничитель) и нулевые счётчики кусков —
// на карту; chunks — кусков (по kChunkPacks пачек, kWideChunk в CubeKernels.cu), packs — пачек всех цветов запуска.
void CubeWide::uploadRuns(const std::vector<int>& colors, const std::vector<int>& starts, const std::vector<int>& counts, int& chunks, int& packs) {
    constexpr int kChunkPacks = 4, kSpare = 32; // пачек в куске; запас мест в массивах запуска
    runs_.clear(), chunks = 0, packs = 0;
    for (const int c : colors) {
        const int n = packsOf(counts[size_t(c)]);
        runs_.insert(runs_.end(), {starts[size_t(c)], counts[size_t(c)], base_[size_t(c)], chunks});
        packs += n, chunks += (n + kChunkPacks - 1) / kChunkPacks;
    }
    runs_.insert(runs_.end(), {0, 0, 0, chunks});
    if (!runArray_ || runArray_->bytes() < runs_.size() * sizeof(int)) runArray_ = std::make_unique<DeviceArray<int>>(device_, runs_.size() + kSpare);
    if (zeros_.size() < colors.size() + 1) zeros_.assign(colors.size() + kSpare, 0), claims_ = std::make_unique<DeviceArray<int>>(device_, zeros_.size());
    runArray_->upload(runs_, runs_.size()), claims_->upload(zeros_, colors.size() + 1);
}

void CubeWide::solveColors(const std::vector<int>& colors, const std::vector<int>& starts, const std::vector<int>& counts, int phase, const void* step) {
    int chunks, packs;
    uploadRuns(colors, starts, counts, chunks, packs);
    if (packs != total_) placeNow(); // запуск размещает только свои пачки — остальным нужен отдельный проход
    int runCount = int(colors.size()), fresh = stale_;
    stale_ = false;
    WideArrays& a = arrays_;
    void* args[] = {a.rigid, a.colored, a.coloredExtra, a.inIsland, a.chain, a.change, packs_->argument(), runArray_->argument(), &runCount, claims_->argument(), &phase,
                    const_cast<void*>(step), &fresh};
    device_.launch(solveColors_, std::min(chunks, WorkerPool::shared().threads()), args, 1);
}

void CubeWide::keep() {
    if (total_ == 0) return;
    void* args[] = {arrays_.colored, packs_->argument(), &total_};
    device_.launch(keep_, total_, args, kBlock);
}

} // namespace kp::gpu
