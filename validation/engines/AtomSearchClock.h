#pragma once
// Одна диагностическая программа, один поток. Единица обоих часов — наносекунда CLOCK_MONOTONIC.
#include <stdint.h>
#include <time.h>

#ifdef __cplusplus
extern "C" {
#endif
enum AtomSearchKind {
    atomRejected, atomSphere, atomFarCertificate, atomRecycleEmpty, atomRecyclePositive,
    atomFreshEmpty, atomFreshPositive, atomSatHitEmpty, atomSatHitPositive,
    atomSatFullEmpty, atomSatFullPositive, atomDisjoint, atomLoop,
    atomProxyUpdate, atomBroadUpdate, atomPlane, atomGjk, atomHull, atomSatFaces, atomSatEdges, atomClip,
    atomSatQuery, atomCandidateInput, atomGjkFar, atomGjkNear,
    atomSearchKinds
};
extern int atomSearchClock;
extern const char* const atomSearchLabels[atomSearchKinds];
extern uint64_t atomSearchCalls[atomSearchKinds], atomSearchNs[atomSearchKinds];
void atomSearchBeginFrame(void);
void atomSearchEndFrame(void);
void atomSearchClose(void);

static inline uint64_t atomSearchMark(void) {
    if (!atomSearchClock) return 0;
    struct timespec value;
    clock_gettime(CLOCK_MONOTONIC,&value);
    return (uint64_t)value.tv_sec*1000000000 + (uint64_t)value.tv_nsec;
}
static inline void atomSearchRecord(enum AtomSearchKind kind,uint64_t start) {
    ++atomSearchCalls[kind];
    if (atomSearchClock) atomSearchNs[kind]+=atomSearchMark()-start;
}
#ifdef __cplusplus
}
struct AtomSearchSpan {
    explicit AtomSearchSpan(AtomSearchKind initial) : start(atomSearchMark()), kind(initial) {}
    ~AtomSearchSpan() { atomSearchRecord(kind,start); }
    uint64_t start;
    AtomSearchKind kind;
};
template<class Operation> decltype(auto) atomSearchTimed(AtomSearchKind kind,Operation operation) {
    const AtomSearchSpan span(kind);
    return operation();
}
#endif
