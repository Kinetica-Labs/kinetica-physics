// Только проверочная сборка GNU ld. Считаем выдачи и работу потоков без часов.
// Обёртка передаёт те же номера в исходную задачу, текущую скорость не измеряет.
#include <math/WorkerPool.h>
#include <atomic>
#include <cstdio>
#include <cstdlib>

using Job = std::function<void(size_t)>;
void run(kp::WorkerPool*,size_t,const Job&) asm("__real_" KP_RUN);
void observe(kp::WorkerPool*,size_t,const Job&) asm("__wrap_" KP_RUN);

namespace {
std::atomic<size_t> calls{0}, requested{0}, completed{0}, participants{0};
struct Summary {
    ~Summary() {
        std::fprintf(stderr,"calls,requested,completed,threads\n%zu,%zu,%zu,%zu\n",
                     calls.load(),requested.load(),completed.load(),participants.load());
        if (completed!=requested) std::abort();
    }
} summary;
}

void observe(kp::WorkerPool* pool,size_t count,const Job& job) {
    ++calls;
    requested+=count;
    run(pool,count,[&](size_t i) {
        thread_local bool seen=false;
        if (!seen) ++participants,seen=true;
        job(i);
        ++completed;
    });
}
