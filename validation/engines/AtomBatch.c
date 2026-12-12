// Крупные физические интервалы на CPU1. Вложенный интервал вычитается ровно один раз.
#include "AtomBatch.h"
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define BATCH_NAME(k,name,n,aux) {name,n,aux},
static const char* const names[][3]={BATCH_OPERATIONS(BATCH_NAME)};
#undef BATCH_NAME
uint64_t batchN[batchCount], batchAux[batchCount], batchCalls[batchCount];
static uint64_t total[batchCount], exclusive[batchCount];
static struct { enum BatchId id; uint64_t start,child; } stack[16];
static unsigned depth,frame;
static FILE* out;
static int active;

void batchInvalid(const char* what) {
    fprintf(stderr,"batch audit: %s\n",what);
    exit(EXIT_FAILURE);
}
static uint64_t tick(void) {
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC,&t)) batchInvalid("clock");
    return (uint64_t)t.tv_sec*UINT64_C(1000000000)+(uint64_t)t.tv_nsec;
}
void batchEnter(enum BatchId id) {
    if (!active) return;
    if (depth==sizeof(stack)/sizeof(stack[0])) batchInvalid("nesting");
    ++batchCalls[id];
    stack[depth].id=id; stack[depth].child=0; stack[depth].start=tick(); ++depth;
}
void batchLeave(enum BatchId id) {
    if (!active) return;
    if (!depth || stack[depth-1].id!=id) batchInvalid("unbalanced physical interval");
    --depth;
    const uint64_t ns=tick()-stack[depth].start;
    if (ns<stack[depth].child) batchInvalid("children exceed enclosing span");
    total[id]+=ns; exclusive[id]+=ns-stack[depth].child;
    if (depth) stack[depth-1].child+=ns;
}
void batchBeginFrame(void) {
    if (!out) {
        const char* path=getenv("KP_ATOM_BATCH"), *threads=getenv("KP_THREADS");
        if (!path || !threads || strcmp(threads,"1")) batchInvalid("requires KP_ATOM_BATCH and KP_THREADS=1");
        out=fopen(path,"w");
        if (!out || fputs("frame,operation,unit,aux_unit,calls,n,aux,exclusive_ns,inclusive_ns\n",out)<0) batchInvalid("output");
    }
    if (active || depth) batchInvalid("frame already started");
    memset(batchN,0,sizeof(batchN)); memset(batchAux,0,sizeof(batchAux)); memset(batchCalls,0,sizeof(batchCalls));
    memset(total,0,sizeof(total)); memset(exclusive,0,sizeof(exclusive)); active=1;
}
void batchEndFrame(void) {
    if (!active || depth) batchInvalid("incomplete frame");
    active=0;
    for (int i=0;i<batchCount;++i)
        if (fprintf(out,"%u,%s,%s,%s,%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 "\n",
                    frame,names[i][0],names[i][1],names[i][2],batchCalls[i],batchN[i],batchAux[i],exclusive[i],total[i])<0)
            batchInvalid("write");
    ++frame;
}
void batchClose(void) {
    if (active || depth || !out || fclose(out)) batchInvalid("incomplete run");
    out=NULL;
}
