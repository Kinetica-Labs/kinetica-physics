#include "ContactKernel.h"
#include "ContactMasses.h"

namespace kp::boxstep {
void prepareScalar(PairList& list, int index) {
    auto& input=list.contacts[index];
    input.scalar=int(list.scalar.size());
    auto& c=list.scalar.emplace_back();
    c.a=input.a, c.b=input.b, c.count=input.count;
    static_cast<PatchMaterial<float>&>(c.patch)=input.patch;
    static_cast<WarmLoad<float>&>(c.load)=input.load;
    const auto& a=list.bodies[c.a]; const auto& b=list.bodies[c.b];
    c.patch.ia=a.inertia, c.patch.ib=b.inertia, c.patch.ma=a.invMass, c.patch.mb=b.invMass;
    for (int i=0; i<c.count; ++i) static_cast<PointInput<float>&>(c.patch.points[i])=input.point(i);
    prepareMasses(c.patch,float(c.count),c.count);
}

void prepareAllScalar(PairList& list) {
    list.scalar.reserve(list.contacts.size());
    for (size_t i=0; i<list.contacts.size(); ++i) prepareScalar(list,int(i));
}

void scalarPass(ScalarConstraint& c, StepArray<FState>& states, const Step& step, Pass pass) {
    switch(pass) {
    case Pass::warm: scalarKernel<Pass::warm>(c,states,step); break;
    case Pass::push: scalarKernel<Pass::push>(c,states,step); break;
    case Pass::relax: scalarKernel<Pass::relax>(c,states,step); break;
    case Pass::bounce: scalarKernel<Pass::bounce>(c,states,step); break;
    }
}
} // namespace kp::boxstep
