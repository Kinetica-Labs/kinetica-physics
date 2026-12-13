// Поштучный решатель касаний: переполнение графа и пачки короче четырёх, как b3SolveContacts_Overflow у Box3D (contact_solver.c).
// Формулы — те же ядра ContactKernel.h, что у широкого решателя, на одной полосе.
#include "ContactKernel.h"
#include "ContactMasses.h"
#include "../threads/ColorPass.h"

namespace kp::boxstep {
// Касание index — в место slot поштучного решателя: материал, тёплый старт, точки, массы.
void prepareScalar(PairList& list, int index, int slot) {
    auto& input=list.contacts[index];
    input.scalar=slot;
    auto& constraint=list.scalar[slot];
    constraint.a=input.a, constraint.b=input.b, constraint.count=input.count;
    static_cast<PatchMaterial<float>&>(constraint.patch)=input.patch;
    static_cast<WarmLoad<float>&>(constraint.load)=input.load;
    const auto& a=list.bodies[constraint.a]; const auto& b=list.bodies[constraint.b];
    constraint.patch.inverseInertiaA=a.inverseInertia, constraint.patch.inverseInertiaB=b.inverseInertia, constraint.patch.invMassA=a.invMass, constraint.patch.invMassB=b.invMass;
    for (int i=0; i<constraint.count; ++i) static_cast<PointInput<float>&>(constraint.patch.points[i])=input.point(i);
    prepareMasses(constraint.patch,float(constraint.count),constraint.count);
}

void prepareAllScalar(PairList& list) {
    list.scalar.resize(list.contacts.size());
    ColorPass{list.task}.run(FrameStage::pack,list.contacts.size(),kParallelContacts,32,[&](size_t begin,size_t end) {
        for (size_t i=begin;i<end;++i) prepareScalar(list,int(i),int(i));
    });
}

void scalarPass(ScalarContactConstraint& constraint, StepArray<BodyState>& states, const Step& step, Pass pass) {
    switch(pass) {
    case Pass::warm: scalarKernel<Pass::warm>(constraint,states,step); break;
    case Pass::push: scalarKernel<Pass::push>(constraint,states,step); break;
    case Pass::relax: scalarKernel<Pass::relax>(constraint,states,step); break;
    case Pass::bounce: scalarKernel<Pass::bounce>(constraint,states,step); break;
    }
}
} // namespace kp::boxstep
