#pragma once
#include "Parallel.h"
#include <dynamics/box_step/ContactSchedule.h>
#include <math/SpinWait.h>
#include <math/StepMemory.h>

namespace kp::boxstep {
// Как в ContactLevels, барьер считает
// завершённые участки, поэтому опоздавший поток не задерживает смену цвета.
struct alignas(64) ColorProgress {
    std::atomic<size_t> taken{0}, done{0};

    template<class Range> void solve(size_t begin, ColorStage stage, const Range& range) {
        const size_t grain=stage.grain ? stage.grain : stage.end-begin;
        const size_t count=(stage.end-begin+grain-1)/grain;
        if (done.load(std::memory_order_acquire)==count) return;
        for (;;) {
            const size_t part=taken.fetch_add(1,std::memory_order_relaxed);
            if (part>=count) break;
            const size_t i=begin+part*grain;
            range(i,std::min(i+grain,stage.end));
            done.fetch_add(1,std::memory_order_release);
        }
        for (long spins=0;done.load(std::memory_order_acquire)<count;++spins) relax(spins);
    }
};

// У участника свой курсор в общем массиве барьеров. Вход снаружи
// (наблюдатель или сочленения) требует возврата в вызывающий поток после прохода.
struct ColorPass {
    ColorProgress* next=nullptr;

    template<class Range> void move(size_t count, const Range& range) {
        if (next) (next++)->solve(0,{count,64},range);
        else ranges(count,kParallelMotion,64,range);
    }
    template<class Range> void contacts(const std::vector<ColorStage>& stages,size_t count,const Range& range) {
        if (stages.empty() || WorkerPool::shared().threads()==1) return range(0,count);
        if (!next) {
            StepArray<ColorProgress> progress(stages.size());
            dispatch(size_t(WorkerPool::shared().threads()),[&](size_t) {
                ColorPass{progress.data()}.contacts(stages,count,range);
            });
            return;
        }
        size_t begin=0;
        for (const auto& stage:stages) {
            (next++)->solve(begin,stage,range);
            begin=stage.end;
        }
    }
};
} // namespace kp::boxstep
