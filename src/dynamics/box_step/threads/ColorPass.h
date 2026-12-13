#pragma once
// Планировщик Box3D (solver.c, be8c73189, MIT; см. THIRD_PARTY_NOTICES.md): стадия кадра режется на блоки, ведущий
// поток публикует её, остальные забирают блоки сами. Стадии цветов идут так же, по одной на цвет и проход.

#include "Parallel.h"
#include <dynamics/box_step/ContactSchedule.h>
#include <math/StepMemory.h>

namespace kp::boxstep {

enum class Pass;  // solver/ContactConstraint.h

// Стадии кадра для планировщика потоков, как b3SolverStageType у Box3D: одна метка — одна стадия на кадр, разметка
// блоков берётся по первому вызову; поиск пар — до properties.
enum class FrameStage { shapes, pairs, candidates, search, merge, empty, properties, prepare, pack, motion, unpack, store, finalize, islands, count };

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

    template<class Range> void contacts(Pass pass, const std::vector<ColorStage>& colors, const Range& range)
    {
        if (m_colors.empty()) initColorStages(colors);
        for (size_t i = 0; i < colors.size(); ++i) {
            const size_t index = size_t(pass) * colors.size() + i;
            executeMainStage(m_colors[index], m_stages.size() + index, ++m_colors[i].syncIndex, range);
        }
    }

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
        std::atomic<int> completionCount{0};
    };

    void initBlocks(Stage& stage, size_t first, size_t count, size_t minimum);
    void initColorStages(const std::vector<ColorStage>& colors);
    void executeStage(Stage& stage, uint64_t syncIndex, int worker);
    void publish(Stage& stage, size_t index, uint64_t syncIndex);

    template<class Range> void executeMainStage(Stage& stage, size_t index, uint64_t syncIndex, const Range& range)
    {
        if (!stage.blockCount) return;
        if (stage.blockCount == 1) {
            const Block block = stage.blocks[0].block;
            return range(block.first, block.end);
        }
        // Опоздавший участник вправе читать задание только после успешного CAS.
        // Последний завершённый блок освобождает ссылку на range ведущего.
        m_context = &range;
        m_executeBlock = [](const void* job, Block block) { (*static_cast<const Range*>(job))(block.first, block.end); };
        publish(stage, index, syncIndex);
    }

    int m_workers;
    std::array<Stage, size_t(FrameStage::count)> m_stages;
    StepArray<Stage> m_colors;
    const void* m_context = nullptr;
    void (*m_executeBlock)(const void*, Block) = nullptr;
    alignas(64) std::atomic<uint64_t> m_syncBits{0};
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

    template<class Range> void move(size_t count, const Range& range) const { run(FrameStage::motion, count, 1, 32, range); }

    template<class Range> void contacts(Pass pass, const std::vector<ColorStage>& colors, size_t count, const Range& range) const
    {
        if (!task || colors.empty()) return range(0, count);
        task->contacts(pass, colors, range);
    }
};

void runSolver(const std::function<void(ColorPass)>& solve);

} // namespace kp::boxstep
