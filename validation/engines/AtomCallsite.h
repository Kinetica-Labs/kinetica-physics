#pragma once
#include <signal.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Пишет один поток, SIGPROF в том же потоке читает одну атомарную метку.
enum Callsite {
    csOutside,csDiscrete,csMotionGate,csCcd,csBroad,csProxyPoses,csPlace,csMark,
    csRebuild,csRefit,csFinalize,csGjkNarrow,csGjkCcd,csGjkOther,csSize
};
extern volatile sig_atomic_t csCurrent;
extern int csInStep;
extern uint64_t csCalls[csSize],csFirst[csSize],csSecond[csSize];
static inline sig_atomic_t csOpen(enum Callsite next) {
    const sig_atomic_t previous=csCurrent;
    if (csInStep) {
        if (next==csGjkOther) {
            if (previous==csDiscrete) next=csGjkNarrow;
            if (previous==csCcd || previous==csMotionGate) next=csGjkCcd;
        }
        ++csCalls[next];
        csCurrent=next;
        __atomic_signal_fence(__ATOMIC_SEQ_CST);
    }
    return previous;
}
static inline void csRestore(sig_atomic_t* previous) {
    __atomic_signal_fence(__ATOMIC_SEQ_CST);
    csCurrent=*previous;
}
#define CS_SCOPE(tag) sig_atomic_t m_csSaved##tag __attribute__((cleanup(csRestore)))=csOpen(tag)
static inline void csUnits(uint64_t first,uint64_t second) {
    if (csInStep) { csFirst[csCurrent]+=first; csSecond[csCurrent]+=second; }
}
void csBegin(void);
void csEnd(void);
void csFinish(void);
#ifdef __cplusplus
}
#endif
