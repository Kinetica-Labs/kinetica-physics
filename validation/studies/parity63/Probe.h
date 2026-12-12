#pragma once
// Только однопоточный прибор g++/gcc 11.4. Прибор и SDK собираются раздельно.
#include <stdint.h>
#include <time.h>

enum Category { Tree, FaceAxes, EdgeAxes, ClipFace, ReducePoints, CheckAxis, ContactCall, Categories };
typedef struct Totals {
    uint64_t ns[Categories], count[Categories];
    int hits, calls, separated, fresh, width;
} Totals;
#ifdef __cplusplus
extern "C" {
#endif
extern Totals probe;
#ifdef __cplusplus
}
#endif

static inline uint64_t tick(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC,&t);
    return (uint64_t)t.tv_sec*1000000000u+(uint64_t)t.tv_nsec;
}

typedef struct Timer { uint64_t since; enum Category id; } Timer;
static inline void recordTime(Timer* timer) {
    probe.ns[timer->id] += tick()-timer->since;
    ++probe.count[timer->id];
}
#define KP_TIMER(name, category) Timer name __attribute__((cleanup(recordTime))) = {tick(),category}
