#pragma once
// Планировщик Box3D (solver.c, be8c73189, MIT; см. THIRD_PARTY_NOTICES.md): стадия кадра режется на блоки, ведущий
// поток публикует её, остальные забирают блоки сами. Уровни областей (ContactSchedule) идут так же, по одной стадии на уровень и проход.

#include "Parallel.h"
#include <dynamics/box_step/ContactSchedule.h>
#include <math/StepMemory.h>

namespace kp::boxstep {

// Стадии кадра для планировщика потоков, как b3SolverStageType у Box3D: одна метка — одна стадия на кадр, разметка
// блоков берётся по первому вызову.
enum class FrameStage { states, shapes, pairs, candidates, search, merge, properties, batches, pack, motion, unpack, finalize, sweep, settle, islands, lifts, pillars, energy, levels, count = levels + 16 };

class SolverTask {
public:
    explicit SolverTask(int workers) : m_workers(workers) {}
    void wait(int worker);
    void finish() { m_syncBits.store(UINT64_MAX, std::memory_order_release); }

    template<class Range> void run(FrameStage work, size_t count, size_t minimum, const Range& range)
    {
        Stage& stage = m_stages[size_t(work)];
        if (!stage.blocks) initBlocks(stage, 0, count, minimum);
        executeMainStage(stage, size_t(work), ++stage.syncIndex, range);
    }

    // Задания, которых никто не ждёт до join: участник берёт их раньше блоков очередной стадии, а стадии идут без него. Память — у
    // тех, кого задания не касаются; range живёт до join.
    template<class Range> void post(FrameStage work, size_t count, const Range& range)
    {
        Stage& stage = m_stages[size_t(work)];
        if (!stage.blocks) initBlocks(stage, 0, count, 1);
        attach(stage, range), ++stage.syncIndex;
        m_posted.store(&stage, std::memory_order_release);
        m_syncBits.store((stage.syncIndex << 31) | size_t(work), std::memory_order_release);
    }
    void join();

private:
    struct Block {
        size_t first, end;
    };
    struct SyncBlock {
        Block block;
        std::atomic<uint64_t> syncIndex{0};
    };
    struct Stage {
        StepArray<SyncBlock> storage;
        SyncBlock* blocks = nullptr;
        int blockCount = 0;
        uint64_t syncIndex = 0; // меняет только ведущий
        const void* context = nullptr;
        void (*execute)(const void*, Block) = nullptr;
        std::atomic<int> completionCount{0};
    };

    void initBlocks(Stage& stage, size_t first, size_t count, size_t minimum);
    void executeStage(Stage& stage, uint64_t syncIndex, int first);
    void publish(Stage& stage, size_t index, uint64_t syncIndex);
    void complete(Stage& stage, uint64_t syncIndex);

    template<class Range> static void attach(Stage& stage, const Range& range)
    {
        stage.context = &range;
        stage.execute = [](const void* job, Block block) { (*static_cast<const Range*>(job))(block.first, block.end); };
    }

    template<class Range> void executeMainStage(Stage& stage, size_t index, uint64_t syncIndex, const Range& range)
    {
        if (!stage.blockCount) return;
        if (stage.blockCount == 1) {
            const Block block = stage.blocks[0].block;
            return range(block.first, block.end);
        }
        // Опоздавший участник вправе читать задание только после успешного CAS.
        // Последний завершённый блок освобождает ссылку на range ведущего.
        attach(stage, range);
        publish(stage, index, syncIndex);
    }

    int m_workers;
    std::array<Stage, size_t(FrameStage::count)> m_stages;
    std::atomic<Stage*> m_posted{nullptr};
    alignas(64) std::atomic<uint64_t> m_syncBits{0};
};

struct Joined { // задания post закончены и при исключении
    SolverTask& task;
    ~Joined() { task.join(); }
};

// Проход по диапазону: потоками планировщика, если он есть и работы хватает, иначе в вызывающем потоке.
// Вне параллельного шага нет таблицы блоков и операций с атомиками.
struct ColorPass {
    SolverTask* task = nullptr;

    template<class Range> void run(FrameStage work, size_t count, size_t minimum, size_t grain, const Range& range) const
    {
        if (!task || count < minimum) return range(0, count);
        task->run(work, count, grain, range);
    }

    template<class Job> void jobs(FrameStage work, size_t count, const Job& job) const
    {
        if (!task) return dispatch(count, job);
        task->run(work, count, 1, [&](size_t begin, size_t end) {
            for (size_t i = begin; i < end; ++i) job(i);
        });
    }

    // Задания [0, count) — рядом с тем, что делает alongside: ведущий берётся за них последним.
    template<class Job, class Act> void alongside(FrameStage work, size_t count, const Job& job, const Act& act) const
    {
        const auto range = [&](size_t begin, size_t end) {
            for (size_t i = begin; i < end; ++i) job(i);
        };
        if (!task || !count) return range(0, count), act();
        task->post(work, count, range);
        const Joined joined{*task};
        act();
    }

    template<class Range> void move(size_t count, const Range& range) const { run(FrameStage::motion, count, 1, 32, range); }

    // Проход по касаниям: уровень за уровнем, в уровне каждая область — одним потоком. range — пачки [begin, end) подряд.
    template<class Range> void contacts(const ContactSchedule& graph, const Range& range) const
    {
        size_t first = 0;
        for (size_t level = 0; level < graph.levels.size(); ++level) {
            const size_t from = first, end = graph.levels[level], work = graph.regions[end - 1] - graph.firstBatch(from);
            const auto solve = [&](size_t a, size_t b) { range(graph.firstBatch(from + a), graph.regions[from + b - 1]); };
            if (!task || end - from < 2 || work < kLeastShared) solve(0, end - from);
            else task->run(FrameStage(int(FrameStage::levels) + int(level)), end - from, 1, solve);
            first = end;
        }
    }
};

void runSolver(const std::function<void(ColorPass)>& solve);

} // namespace kp::boxstep
