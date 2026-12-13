// Перенос b3SolverTask и его стадий, Box3D be8c73189, MIT.
#include "ColorPass.h"
#include <math/SpinWait.h>

namespace kp::boxstep {
namespace {
struct BlockDim { size_t size, count; };

BlockDim computeBlockCount(size_t items,size_t minimum,size_t maxBlocks) {
    if (!items) return {};
    const size_t size=items<=minimum*maxBlocks ? minimum : (items+maxBlocks-1)/maxBlocks;
    return {size,(items+size-1)/size};
}

int workerStartIndex(int worker,int blocks,int workers) {
    if (blocks<=workers) return worker<blocks ? worker : -1;
    const int perWorker=blocks/workers;
    const int remainder=blocks-perWorker*workers;
    return perWorker*worker+std::min(remainder,worker);
}
} // namespace

void SolverTask::initBlocks(Stage& stage,size_t first,size_t count,size_t minimum) {
    const auto dim=computeBlockCount(count,minimum,4*size_t(m_workers));
    // Блоки с атомиками нельзя перемещать по одному. Меняем буфер целиком.
    StepArray<SyncBlock>(dim.count).swap(stage.storage);
    stage.blocks=stage.storage.data();
    stage.blockCount=int(dim.count);
    for (size_t i=0;i<dim.count;++i) {
        const size_t start=i*dim.size;
        stage.blocks[i].block={first+start,first+std::min(start+dim.size,count)};
    }
}

// Номера блоков одного цвета общие у прогрева, решения, релаксации и отскока.
// Смешанные пачки и переполнение имеют только один блок.
void SolverTask::initColorStages(const std::vector<ColorStage>& colors) {
    StepArray<Stage>(4*colors.size()).swap(m_colors);
    size_t first=0;
    for (size_t i=0;i<colors.size();++i) {
        const size_t count=colors[i].end-first;
        initBlocks(m_colors[i],first,count,colors[i].grain ? colors[i].grain : count);
        for (size_t pass=1;pass<4;++pass) {
            auto& stage=m_colors[pass*colors.size()+i];
            stage.blocks=m_colors[i].blocks;
            stage.blockCount=m_colors[i].blockCount;
        }
        first=colors[i].end;
    }
}

void SolverTask::executeStage(Stage& stage,uint64_t syncIndex,int worker) {
    const int count=stage.blockCount;
    int index=workerStartIndex(worker,count,m_workers);
    if (index<0) return;
    int completed=0;
    for (int i=0;i<count;++i) {
        auto& block=stage.blocks[index];
        uint64_t previous=syncIndex-1;
        if (block.syncIndex.compare_exchange_strong(previous,syncIndex,std::memory_order_relaxed)) {
            m_executeBlock(m_context,block.block);
            ++completed;
        }
        if (++index==count) index=0;
    }
    if (completed) stage.completionCount.fetch_add(completed,std::memory_order_release);
}

// 33 бита на 3·INT_MAX + 2 прохода по цветам, 31 бит на номер стадии.
// Публикация открывает чтение данных. Счётчик закрывает все записи стадии.
void SolverTask::publish(Stage& stage,size_t index,uint64_t syncIndex) {
    m_syncBits.store((syncIndex<<31)|index,std::memory_order_release);
    executeStage(stage,syncIndex,0);
    for (long spins=0;stage.completionCount.load(std::memory_order_acquire)!=stage.blockCount;++spins)
        relax(spins);
    stage.completionCount.store(0,std::memory_order_relaxed);
}

void SolverTask::wait(int worker) {
    uint64_t last=0;
    bool solving=false;
    for (;;) {
        uint64_t bits;
        int spins=0;
        while ((bits=m_syncBits.load(std::memory_order_acquire))==last) {
            // Box3D уступает ядро после 5 кругов по две паузы; с 64 кругами, сборка с блоком цвета в 8 пачек,
            // участник реже сидит в sched_yield, когда ведущий открывает стадию (замер — validation/attempts.jsonl).
            if (spins>64) { std::this_thread::yield(); spins=0; }
            else { relax(0); relax(0); ++spins; }
        }
        if (bits==UINT64_MAX) return;
        last=bits;
        const auto index=uint32_t(bits)&0x7fffffffu;
        // Поиск идёт в режиме вызывающего. Граница с решателем
        // проходится один раз, даже если участник пропустил несколько стадий.
        if (!solving && index>=size_t(FrameStage::properties)) {
            FloatControl::read().flush().write();
            solving=true;
        }
        auto& stage=index<m_stages.size() ? m_stages[index] : m_colors[index-m_stages.size()];
        executeStage(stage,bits>>31,worker);
    }
}

void runSolver(const std::function<void(ColorPass)>& solve) {
    auto& pool=WorkerPool::shared();
    SolverTask task(pool.threads());
    const auto mode=FloatControl::read();
    pool.runWorkers([&](int index,int workers) {
        if (workers==1) return solve({});
        if (index) {
            const ScopedFloatControl control(mode);
            return task.wait(index);
        }
        // Нулевой номер всегда принадлежит вызывающему. Ведущий может
        // завершить все стадии, даже если остальные ещё не запущены.
        try { solve({&task}); }
        catch (...) { task.finish(); throw; }
        task.finish();
    });
}
} // namespace kp::boxstep
