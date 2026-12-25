// Планировщик потоков кадра (FrameScheduler.h): перенос b3SolverTask и его стадий, Box3D be8c73189, MIT.
#include "FrameScheduler.h"
#include "SpinWait.h"

namespace kp {
namespace {

// Кругов ожидания на паузах, после которых поток уступает ядро. Box3D уступает после пяти; здесь ведущий
// открывает стадии часто, и ушедший в sched_yield поток возвращается поздно (validation/attempts.jsonl).
constexpr int kRoundsBeforeYield = 64;

// Блоков на поток: больше одного, чтобы быстрый поток мог подобрать блоки за медленным.
constexpr size_t kBlocksPerThread = 4;

struct BlockSplit {
    size_t blockSize, blockCount;
};

// Режет items элементов на блоки по grain, а если их выйдет больше maxBlocks — на maxBlocks блоков поровну.
// Последний блок — остаток.
BlockSplit splitIntoBlocks(size_t items, size_t grain, size_t maxBlocks) {
    if (!items) return {};
    const size_t blockSize = items <= grain * maxBlocks ? grain : (items + maxBlocks - 1) / maxBlocks;
    return {blockSize, (items + blockSize - 1) / blockSize};
}

// С какого блока начинает поток. Блоков меньше потоков — каждому свой, лишним −1; иначе блоки делятся подряд,
// и первые remainder потоков получают на блок больше.
int firstBlockOf(int worker, int blockCount, int threadCount) {
    if (blockCount <= threadCount) return worker < blockCount ? worker : -1;
    const int perThread = blockCount / threadCount;
    const int remainder = blockCount - perThread * threadCount;
    return perThread * worker + std::min(remainder, worker);
}

} // namespace

void runOnWorkers(const std::function<void(StageRunner)>& frameWork) {
    auto& pool = WorkerPool::shared();
    FrameScheduler scheduler(pool.threads());
    const auto mode = FloatControl::read();
    pool.runWorkers([&](int index, int threadCount) {
        if (threadCount == 1) return frameWork({});
        if (index) {
            const ScopedFloatControl control(mode);
            return scheduler.workerLoop(index);
        }
        // Нулевой номер всегда у вызывающего: ведущий может закончить стадии, пока остальные ещё не запущены.
        try {
            frameWork({&scheduler});
        } catch (...) {
            scheduler.stopWorkers();
            throw;
        }
        scheduler.stopWorkers();
    });
}

// Ждёт, пока ведущий не сменит сигнал: сначала на паузах, чтобы застать начало стадии, потом уступая ядро.
uint64_t FrameScheduler::awaitSignal(uint64_t seen) const {
    uint64_t signal;
    int rounds = 0;
    while ((signal = m_signal.load(std::memory_order_acquire)) == seen) {
        if (rounds > kRoundsBeforeYield) {
            std::this_thread::yield();
            rounds = 0;
        } else {
            relax(0); // пауза процессора; в круге их две
            relax(0);
            ++rounds;
        }
    }
    return signal;
}

// Поток ждёт, пока ведущий откроет стадию, и берёт её блоки. Задания post, если они есть, берутся раньше, и
// каждый поток начинает со своего блока заданий, чтобы потоки не толпились у одного.
void FrameScheduler::workerLoop(int worker) {
    uint64_t seen = 0;
    for (;;) {
        const uint64_t signal = awaitSignal(seen);
        if (signal == kStopSignal) return;
        seen = signal;
        if (Stage* posted = m_posted.load(std::memory_order_acquire))
            takeBlocks(*posted, posted->launch, (worker - 1) % posted->blockCount);
        Stage& stage = m_stages[stageOf(signal)];
        takeBlocks(stage, launchOf(signal), firstBlockOf(worker, stage.blockCount, m_threadCount));
    }
}

// Запись сигнала (release) открывает потокам данные ведущего; счётчик завершённых блоков (acquire) собирает
// для ведущего все записи стадии.
void FrameScheduler::openStage(Stage& stage, size_t stageIndex, uint64_t launch) {
    m_signal.store(signalOf(launch, stageIndex), std::memory_order_release);
    finishStage(stage, launch);
}

// Ведущий берёт блоки с первого и ждёт, пока остальные закончат свои.
void FrameScheduler::finishStage(Stage& stage, uint64_t launch) {
    takeBlocks(stage, launch, 0);
    for (long spins = 0; stage.completedBlocks.load(std::memory_order_acquire) != stage.blockCount; ++spins)
        relax(spins);
    stage.completedBlocks.store(0, std::memory_order_relaxed);
}

void FrameScheduler::join() {
    Stage& stage = *m_posted.load(std::memory_order_relaxed);
    finishStage(stage, stage.launch);
    m_posted.store(nullptr, std::memory_order_relaxed);
}

// Берёт ещё не взятые блоки по кругу, начиная с first; first меньше нуля — для этого потока блоков нет.
void FrameScheduler::takeBlocks(Stage& stage, uint64_t launch, int first) {
    if (first < 0) return;
    const int count = stage.blockCount;
    int index = first;
    int completed = 0;
    for (int i = 0; i < count; ++i) {
        auto& block = stage.blocks[index];
        uint64_t previous = launch - 1;
        // Сначала блок только читается: занятый блок не отбирает строку кэша у того, кто его считает.
        if (block.takenInLaunch.load(std::memory_order_relaxed) == previous &&
            block.takenInLaunch.compare_exchange_strong(previous, launch, std::memory_order_relaxed)) {
            stage.execute(stage.context, block.block);
            ++completed;
        }
        if (++index == count) index = 0;
    }
    if (completed) stage.completedBlocks.fetch_add(completed, std::memory_order_release);
}

void FrameScheduler::initBlocks(Stage& stage, size_t count, size_t grain) {
    const auto split = splitIntoBlocks(count, grain, kBlocksPerThread * size_t(m_threadCount));
    // Блоки с атомиками нельзя перемещать по одному, поэтому буфер меняется целиком.
    StepArray<SyncBlock>(split.blockCount).swap(stage.storage);
    stage.blocks = stage.storage.data();
    stage.blockCount = int(split.blockCount);
    for (size_t i = 0; i < split.blockCount; ++i) {
        const size_t start = i * split.blockSize;
        stage.blocks[i].block = {start, std::min(start + split.blockSize, count)};
    }
}

} // namespace kp
