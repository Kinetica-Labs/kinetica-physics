// Только проверочная сборка GNU ld. Один вызов каждого участника за шаг.
#include <math/WorkerPool.h>
#include <atomic>
#include <cstdio>
#include <cstdlib>

using Job = std::function<void(size_t)>;
using WorkerJob = kp::WorkerPool::WorkerJob;
void run(kp::WorkerPool*,size_t,const Job&) asm("__real_" KP_RUN);
void observe(kp::WorkerPool*,size_t,const Job&) asm("__wrap_" KP_RUN);
void workers(kp::WorkerPool*,const WorkerJob&) asm("__real_" KP_WORKERS);
void observeWorkers(kp::WorkerPool*,const WorkerJob&) asm("__wrap_" KP_WORKERS);

namespace {
std::atomic<size_t> calls{0}, requested{0}, completed{0}, participants{0}, teams{0};
struct Summary {
    ~Summary() {
        std::fprintf(stderr,"calls,requested,completed,threads,teams\n%zu,%zu,%zu,%zu,%zu\n",
                     calls.load(),requested.load(),completed.load(),participants.load(),teams.load());
        if (completed!=requested) std::abort();
    }
} summary;

void visit() {
    thread_local bool seen=false;
    if (!seen) ++participants,seen=true;
    ++completed;
}
}

void observe(kp::WorkerPool* pool,size_t count,const Job& job) {
    ++calls;
    requested+=count;
    run(pool,count,[&](size_t i) {
        job(i);
        visit();
    });
}

void observeWorkers(kp::WorkerPool* pool,const WorkerJob& job) {
    ++teams;
    requested+=pool->threads();
    workers(pool,[&](int index,int count) {
        if (count!=pool->threads() || index<0 || index>=count) std::abort();
        job(index,count);
        visit();
    });
}
