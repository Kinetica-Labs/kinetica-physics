// Linux 5153a74. GNU ld directs the external call into this wrapper in the diagnostic executable only.
#include "AtomSolverPacking.h"
#include "solver/ContactConstraint.h"

#ifndef KP_ATOM_UPDATE_SCHEDULE
#error "Pass the mangled updateSchedule symbol from this static library"
#endif
#define KP_ATOM_NAME_(sym) #sym
#define KP_ATOM_NAME(sym) KP_ATOM_NAME_(sym)

namespace kp::boxstep {
using Memories=std::vector<ContactMemory>;
using Bodies=StepArray<BodySolverData>;
void realSchedule(ContactSchedule&,const PairList&,const Bodies&,Memories&)
    asm("__real_" KP_ATOM_NAME(KP_ATOM_UPDATE_SCHEDULE));
void inspectSchedule(ContactSchedule&,const PairList&,const Bodies&,Memories&)
    asm("__wrap_" KP_ATOM_NAME(KP_ATOM_UPDATE_SCHEDULE));

namespace {
void inspect(const Batch& batch,const PairList& list,const Memories& memory,AtomSolverCounts& out) {
    int rows[8]={};
    const bool wide=batch.packet>=0;
    atomSolverRequire(batch.count>0 && batch.count<=8 && (batch.count>=4)==wide,"invalid prepared batch");
    for (int lane=0;lane<batch.count;++lane) {
        const auto& c=list.contacts[batch.contact[lane]];
        rows[lane]=c.count;
        atomSolverRequire(c.count>=1 && c.count<=4,"prepared Kinetica patch size");
        const bool overflow=memory[c.memorySlot].color==23;
        out.overflowPatches+=overflow;
        out.overflowWide+=overflow && wide;
        if (!wide) atomSolverScalar(&out,c.count);
        for (int j=0;j<c.count;++j) out.zeroWarmRows+=c.load.normal[j]==0.0f;
    }
    if (wide) atomSolverPacket(&out,rows,batch.count);
}
}
void inspectSchedule(ContactSchedule& graph,const PairList& list,const Bodies& bodies,Memories& memory) {
    realSchedule(graph,list,bodies,memory);
    const char* path=::getenv("KP_SOLVER_PACKING");
    if (!path) return;
    atomSolverRequire(__builtin_cpu_supports("avx2"),"requires compiled W8 and runtime AVX2");
    AtomSolverCounts out{};
    for (const auto& batch:graph.batches) inspect(batch,list,memory,out);
    atomSolverRequire(out.packets==static_cast<long long>(graph.packets),"wrong Kinetica packet count");
    atomSolverRequire(out.widePatches+out.scalarPatches==static_cast<long long>(list.contacts.size()),"unaccounted Kinetica patches");
    atomSolverWrite(path,&out);
}
} // namespace kp::boxstep
