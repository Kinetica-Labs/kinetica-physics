#include "AtomSearchClock.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int atomSearchClock;
uint64_t atomSearchCalls[atomSearchKinds], atomSearchNs[atomSearchKinds];
static FILE* output;
static int frame;
const char* const atomSearchLabels[]={
    "filtered","sphere_reject","far_certificate","recycle_empty","recycle_positive",
    "fresh_empty","fresh_positive","sat_hit_empty","sat_hit_positive","sat_full_empty","sat_full_positive",
    "disjoint","candidate_loop","proxy_update","broad_update","plane_test","gjk_distance","hull_manifold",
    "sat_faces","sat_edges","face_clip","sat_combined","input_candidates","gjk_far","gjk_near"
};
_Static_assert(sizeof(atomSearchLabels)/sizeof(*atomSearchLabels)==atomSearchKinds,"atomic search labels");

static void failure(const char* message) {
    fprintf(stderr,"search audit: %s\n",message);
    exit(EXIT_FAILURE);
}
static void setup(void) {
    const char* path=getenv("KP_ATOM_SEARCH");
    const char* threads=getenv("KP_THREADS");
    const char* timed=getenv("KP_ATOM_SEARCH_CLOCK");
    if (!threads || strcmp(threads,"1")!=0 || !path) failure("requires KP_THREADS=1 and KP_ATOM_SEARCH");
    if (timed && strcmp(timed,"0")!=0 && strcmp(timed,"1")!=0) failure("KP_ATOM_SEARCH_CLOCK must be 0 or 1");
    atomSearchClock=!timed || strcmp(timed,"1")==0;
    output=fopen(path,"w");
    if (!output || fputs("frame,level,operation,calls,ns\n",output)<0) failure("cannot open output");
    // Та же пара штампов и тот же счётчик, что и в теле цикла. Калибровка не вычитается молча.
    if (atomSearchClock) {
        const int repeats=10000;
        const uint64_t start=atomSearchMark();
        for (int i=0;i<repeats;++i) { const uint64_t mark=atomSearchMark(); atomSearchRecord(atomLoop,mark); }
        const uint64_t elapsed=atomSearchMark()-start;
        fprintf(stderr,"empty_recorded_ns=%.6f complete_call_ns=%.6f samples=%d\n",
                (double)atomSearchNs[atomLoop]/repeats,(double)elapsed/repeats,repeats);
    }
}
void atomSearchBeginFrame(void) {
    if (!output) setup();
    memset(atomSearchCalls,0,sizeof(atomSearchCalls));
    memset(atomSearchNs,0,sizeof(atomSearchNs));
}
void atomSearchEndFrame(void) {
    uint64_t classified=0;
    for (int i=0;i<atomLoop;++i) classified+=atomSearchCalls[i];
    if (classified!=atomSearchCalls[atomCandidateInput]) failure("unclassified or duplicated candidates");
    for (int i=0;i<atomSearchKinds;++i) {
        const char* level=i<atomLoop ? "candidate" : i==atomLoop ? "loop" : "detail";
        if (fprintf(output,"%d,%s,%s,%llu,%llu\n",frame,level,atomSearchLabels[i],
                    (unsigned long long)atomSearchCalls[i],(unsigned long long)atomSearchNs[i])<0)
            failure("failed to write frame");
    }
    ++frame;
}
void atomSearchClose(void) {
    if (!output || fclose(output)!=0) failure("incomplete search audit");
    output=NULL;
}
