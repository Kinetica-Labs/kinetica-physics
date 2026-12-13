#include "ContactKernel.h"
#include "ContactMasses.h"
#include "../threads/ColorPass.h"

namespace kp::boxstep {
void prepareScalar(PairList& list, int index, int slot) {
    auto& input=list.contacts[index];
    input.scalar=slot;
    auto& c=list.scalar[slot];
    c.a=input.a, c.b=input.b, c.count=input.count;
    static_cast<PatchMaterial<float>&>(c.patch)=input.patch;
    static_cast<WarmLoad<float>&>(c.load)=input.load;
    const auto& a=list.bodies[c.a]; const auto& b=list.bodies[c.b];
    c.patch.inverseInertiaA=a.inverseInertia, c.patch.inverseInertiaB=b.inverseInertia, c.patch.invMassA=a.invMass, c.patch.invMassB=b.invMass;
    for (int i=0; i<c.count; ++i) static_cast<PointInput<float>&>(c.patch.points[i])=input.point(i);
    prepareMasses(c.patch,float(c.count),c.count);
}

void prepareAllScalar(PairList& list) {
    list.scalar.resize(list.contacts.size());
    ColorPass{list.task}.run(Work::pack,list.contacts.size(),kParallelContacts,32,[&](size_t begin,size_t end) {
        for (size_t i=begin;i<end;++i) prepareScalar(list,int(i),int(i));
    });
}

void scalarPass(ScalarContactConstraint& c, StepArray<BodyState>& states, const Step& step, Pass pass) {
    switch(pass) {
    case Pass::warm: scalarKernel<Pass::warm>(c,states,step); break;
    case Pass::push: scalarKernel<Pass::push>(c,states,step); break;
    case Pass::relax: scalarKernel<Pass::relax>(c,states,step); break;
    case Pass::bounce: scalarKernel<Pass::bounce>(c,states,step); break;
    }
}
} // namespace kp::boxstep
