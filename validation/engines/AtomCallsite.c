#include "AtomCallsite.h"
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

volatile sig_atomic_t csCurrent=csOutside;
int csInStep;
uint64_t csCalls[csSize],csFirst[csSize],csSecond[csSize];
static FILE* out;
static unsigned frame;
static const char* const names[]={"outside","discrete","motion_gate","ccd","broad","proxy_poses","k_place_proxy",
                                 "b_mark_proxy","rebuild","refit","finalize","gjk_discrete","gjk_ccd","gjk_other"};
_Static_assert(sizeof(names)/sizeof(names[0])==csSize,"tag names");
static void require(int valid) {
    if (!valid) { fputs("invalid callsite sample or output\n",stderr); exit(EXIT_FAILURE); }
}
void csBegin(void) {
    require(!csInStep && csCurrent==csOutside);
    if (!out) {
        const char* path=getenv("KP_CALLSITE_COUNTS");
        require(path!=NULL);
        out=fopen(path,"w");
        require(out && fprintf(out,"frame,code,tag,calls,first,second\n")>0);
    }
    memset(csCalls,0,sizeof(csCalls));
    memset(csFirst,0,sizeof(csFirst));
    memset(csSecond,0,sizeof(csSecond));
    csInStep=1;
}
void csEnd(void) {
    require(csInStep && csCurrent==csOutside);
    csInStep=0;
    for (int i=0;i<csSize;++i)
        require(fprintf(out,"%u,%d,%s,%" PRIu64 ",%" PRIu64 ",%" PRIu64 "\n",frame,i,names[i],
                        csCalls[i],csFirst[i],csSecond[i])>0);
    ++frame;
}
void csFinish(void) {
    require(!csInStep && out && fclose(out)==0);
    out=NULL;
}
