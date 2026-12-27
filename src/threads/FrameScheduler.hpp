#pragma once
// Раздаёт потокам работу одного кадра. Кадр идёт стадиями (FrameStage), стадия режется на блоки, и все
// потоки, ведущий тоже, разбирают блоки, пока они не кончатся. Потоки берутся у WorkerPool один раз на кадр
// (runOnWorkers) и между стадиями ждут у одного атомарного слова, а не засыпают: короткая стадия стоит почти
// столько же, сколько её работа, а WorkerPool::run будит потоки заново на каждое задание. Устройство и стадии —
// как b3SolverTask и b3SolverStageType у Box3D (solver.c, be8c73189, MIT; см. THIRD_PARTY_NOTICES.md).
//
// Ведущий — поток, вызвавший шаг (номер 0): он открывает стадию и работает наравне с остальными. Стадии кадра
// обращаются к потокам через StageRunner: без планировщика тот считает стадию подряд в вызывающем потоке.

#include "threads/Parallel.hpp"
#include "memory/StepMemory.hpp"

namespace kp {

// Метка стадии кадра. Таблица блоков составляется при первом запуске метки в кадре, поэтому все запуски одной
// метки в одном кадре обязаны делить одну и ту же работу.
enum class FrameStage {
    States,     // скорости тел в начале кадра
    Shapes,     // рамки форм тел
    Pairs,      // поиск пар в дереве рамок
    Candidates, // найденные пары — по ведёркам (группам подряд идущих тел), в каждом они упорядочиваются
    Search,     // касания каждой пары
    Merge,      // касания, найденные разными потоками, — в общий массив
    Properties, // масса, инерция и прибавки скорости от сил
    Batches,    // расстановка касаний по пачкам
    Pack,       // касания готовятся к решению: пачками в полосы или по одному (в кадре одно из двух)
    Renew,      // площадки ушедших пар ищутся заново посреди кадра
    Motion,     // сдвиг поз за подшаг
    Unpack,     // полосы пачки — обратно в касания
    Finalize,   // позы тел в конце кадра
    Sweep,      // доля кадра до препятствия у быстрого тела
    Truncate,   // остановка быстрого тела у препятствия
    Islands,    // острова, которые решает точный решатель
    Lifts,      // сколько каждое касание держит вверх (для столбиков)
    Pillars,    // столбики
    Energy,     // ограничение прироста энергии (EnergyGuard)
    Levels,     // уровни расписания касаний (ContactSchedule): уровень k — Levels + k, уровней не больше 16
    Count = Levels + 16
};

class FrameScheduler {
public:
    explicit FrameScheduler(int threadCount) : m_threadCount(threadCount) {}

    // Ведущий решает стадию с меткой label и возвращается, когда закончен последний блок. Работа — count
    // элементов, блок — от grain элементов; range(begin, end) обрабатывает элементы [begin, end).
    template<class Range> void run(FrameStage label, size_t count, size_t grain, const Range& range) {
        Stage& stage = m_stages[size_t(label)];
        if (!stage.blocks) initBlocks(stage, count, grain);
        runAsLeader(stage, size_t(label), ++stage.launch, range);
    }

    // Ведущий запускает count заданий с меткой label и сразу идёт дальше; join ждёт их конца. Потоки берут
    // задания раньше блоков очередной стадии, и пока задания идут, стадии считаются без этих потоков. Задания
    // и стадии, что идут рядом с ними, обязаны работать с разной памятью. range живёт до join.
    template<class Range> void post(FrameStage label, size_t count, const Range& range) {
        Stage& stage = m_stages[size_t(label)];
        if (!stage.blocks) initBlocks(stage, count, 1);
        attach(stage, range);
        ++stage.launch;
        m_posted.store(&stage, std::memory_order_release);
        m_signal.store(signalOf(stage.launch, size_t(label)), std::memory_order_release);
    }
    void join();

    // Остальные потоки: берут блоки стадий, которые открывает ведущий, пока он не вызовет stopWorkers.
    void workerLoop(int worker);
    void stopWorkers() { m_signal.store(kStopSignal, std::memory_order_release); }

private:
    struct Block {
        size_t first, end; // элементы [first, end)
    };
    struct SyncBlock {
        Block block;
        std::atomic<uint64_t> takenInLaunch{0}; // номер запуска, в котором блок взят последний раз
    };
    struct Stage {
        StepArray<SyncBlock> storage;
        SyncBlock* blocks = nullptr; // пусто, пока таблица блоков не составлена
        int blockCount = 0;
        uint64_t launch = 0;                           // сколько раз стадию запускали; меняет только ведущий
        const void* context = nullptr;                 // задание ведущего (range) ...
        void (*execute)(const void*, Block) = nullptr; // ... и как вызвать его на блоке
        std::atomic<int> completedBlocks{0};           // блоков, которые потоки уже решили в этом запуске
    };

    // Сигнал — слово, у которого потоки ждут ведущего: в старших 33 битах номер запуска, в младших 31 — номер
    // стадии (метка FrameStage).
    static constexpr int kStageBits = 31;
    static constexpr uint64_t kStopSignal = UINT64_MAX;
    static uint64_t signalOf(uint64_t launch, size_t stageIndex) { return (launch << kStageBits) | stageIndex; }
    static size_t stageOf(uint64_t signal) { return uint32_t(signal) & ((1u << kStageBits) - 1); }
    static uint64_t launchOf(uint64_t signal) { return signal >> kStageBits; }

    void initBlocks(Stage& stage, size_t count, size_t grain);
    uint64_t awaitSignal(uint64_t seen) const;
    void takeBlocks(Stage& stage, uint64_t launch, int first);
    void openStage(Stage& stage, size_t stageIndex, uint64_t launch);
    void finishStage(Stage& stage, uint64_t launch);

    template<class Range> static void attach(Stage& stage, const Range& range) {
        stage.context = &range;
        stage.execute = [](const void* job, Block block) { (*static_cast<const Range*>(job))(block.first, block.end); };
    }

    template<class Range> void runAsLeader(Stage& stage, size_t stageIndex, uint64_t launch, const Range& range) {
        if (!stage.blockCount) return;
        if (stage.blockCount == 1) {
            const Block block = stage.blocks[0].block;
            return range(block.first, block.end);
        }
        // Опоздавший поток читает задание, только выиграв блок, а значит, пока ведущий ещё ждёт и range жив:
        // последний завершённый блок отпускает ведущего.
        attach(stage, range);
        openStage(stage, stageIndex, launch);
    }

    int m_threadCount; // вместе с ведущим
    std::array<Stage, size_t(FrameStage::Count)> m_stages;
    std::atomic<Stage*> m_posted{nullptr};         // стадия, запущенная post и ещё не завершённая join
    alignas(64) std::atomic<uint64_t> m_signal{0}; // ведущий пишет сюда сигнал, потоки ждут его смены
};

// Дожидается заданий post при любом выходе из области, в том числе при исключении.
struct JoinOnExit {
    FrameScheduler& scheduler;
    ~JoinOnExit() { scheduler.join(); }
};

// Работа стадии потоками планировщика, если он есть и работы хватает, иначе подряд в вызывающем потоке. Вне
// параллельного шага нет ни таблицы блоков, ни операций с атомиками.
struct StageRunner {
    FrameScheduler* scheduler = nullptr;

    // range(begin, end) обрабатывает элементы [begin, end) из count; меньше minimum — в вызывающем потоке.
    template<class Range>
    void run(FrameStage label, size_t count, size_t minimum, size_t grain, const Range& range) const {
        if (!scheduler || count < minimum) return range(0, count);
        scheduler->run(label, count, grain, range);
    }

    // job(i) для каждого i из [0, count); без планировщика задания идут в пуле (runOnPool).
    template<class Job> void runJobs(FrameStage label, size_t count, const Job& job) const {
        if (!scheduler) return runOnPool(count, job);
        scheduler->run(label, count, 1, [&](size_t begin, size_t end) {
            for (size_t i = begin; i < end; ++i) job(i);
        });
    }

    // Пока остальные потоки решают задания [0, count), ведущий выполняет act; оставшиеся задания доделывает
    // последним.
    template<class Job, class Act>
    void runJobsWhile(FrameStage label, size_t count, const Job& job, const Act& act) const {
        const auto range = [&](size_t begin, size_t end) {
            for (size_t i = begin; i < end; ++i) job(i);
        };
        if (!scheduler || !count) {
            range(0, count);
            return act();
        }
        scheduler->post(label, count, range);
        const JoinOnExit joined{*scheduler};
        act();
    }

    template<class Range> void runMotion(size_t count, const Range& range) const {
        run(FrameStage::Motion, count, 1, 32, range);
    }
};

// Считает кадр на потоках пула: вызывающий — ведущий и выполняет frameWork, остальные идут в workerLoop.
// Каждый поток берёт режим чисел вызывающего.
void runOnWorkers(const std::function<void(StageRunner)>& frameWork);

} // namespace kp
