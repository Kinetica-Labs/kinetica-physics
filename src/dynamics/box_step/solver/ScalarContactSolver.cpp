// Поштучный решатель касаний: переполнение графа и пачки короче четырёх, как b3SolveContacts_Overflow у Box3D (contact_solver.c).
// Формулы — те же ядра ContactKernel.h, что у широкого решателя, на одной полосе.
#include "ContactKernel.h"
#include "ContactMasses.h"
#include "../threads/ColorPass.h"

namespace kp::boxstep {

void prepareScalar(PairList& list, const Step& step, int index, int slot)
{
    const Contact& contact = list.contacts[size_t(index)];
    ScalarContactConstraint& constraint = list.scalar[size_t(slot)] = {};
    constraint.a = contact.a(), constraint.b = contact.b(), constraint.count = contact.count, constraint.contact = index;
    const BodySolverData &a = list.data[size_t(constraint.a)], &b = list.data[size_t(constraint.b)];
    Patch<float>& patch = constraint.patch;
    patch.normal = contact.normal, patch.t1 = tangentOf(patch.normal), patch.t2 = patch.t1.cross(patch.normal);
    patch.friction = contact.friction, patch.restitution = contact.restitution;
    patch.inverseInertiaA = a.inverseInertia, patch.inverseInertiaB = b.inverseInertia, patch.invMassA = a.invMass, patch.invMassB = b.invMass;
    for (size_t i = 0; i < contact.count; ++i) static_cast<PointInput<float>&>(patch.points[i]) = contact.points[i];
    prepareMasses(patch, float(constraint.count), constraint.count);
    if (step.rolling > 0) prepareRolling(patch), constraint.load.rolling = contact.rolling;
    constraint.load.normal = contact.load.normal, constraint.load.twist = contact.load.twist;
    constraint.load.tangent1 = patch.t1.dot(contact.load.tangent), constraint.load.tangent2 = patch.t2.dot(contact.load.tangent);
}

void prepareAllScalar(PairList& list, const Step& step)
{
    list.scalar.resize(list.contacts.size());
    ColorPass{list.task}.run(FrameStage::pack, list.contacts.size(), kParallelContacts, 32, [&](size_t begin, size_t end) {
        for (size_t i = begin; i < end; ++i) prepareScalar(list, step, int(i), int(i));
    });
}

void storeScalar(PairList& list, const ScalarContactConstraint& constraint)
{
    Contact& contact = list.contacts[size_t(constraint.contact)];
    const Load<float>& load = constraint.load;
    contact.load = {load.normal, load.tangent1 * constraint.patch.t1 + load.tangent2 * constraint.patch.t2, load.twist};
    contact.rolling = load.rolling;
}

void scalarPass(ScalarContactConstraint& constraint, StepArray<BodyState>& states, const Step& step, Pass pass)
{
    switch (pass) {
    case Pass::warm: scalarKernel<Pass::warm>(constraint, states, step); break;
    case Pass::push: scalarKernel<Pass::push>(constraint, states, step); break;
    case Pass::relax: scalarKernel<Pass::relax>(constraint, states, step); break;
    case Pass::bounce: scalarKernel<Pass::bounce>(constraint, states, step); break;
    }
}

} // namespace kp::boxstep
