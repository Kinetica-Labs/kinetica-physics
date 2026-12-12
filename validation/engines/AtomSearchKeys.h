#pragma once
#include "AtomSearchClock.h"

#ifdef __cplusplus
extern "C" {
#endif
void atomRouteMapShape(int shape,int body,int part);
void atomRouteBegin(void);
void atomRouteEnd(void);
void atomRouteClose(void);
void atomRoutePair(int a,int b,int pa,int pb,enum AtomSearchKind route);
void atomRouteNative(int shapeA,int shapeB,enum AtomSearchKind route);
#ifdef __cplusplus
}
struct AtomRouteCandidate {
    const int* key;
    const AtomSearchKind* kind;
    ~AtomRouteCandidate() { atomRoutePair(key[0],key[1],key[2],key[3],*kind); }
};
#endif
