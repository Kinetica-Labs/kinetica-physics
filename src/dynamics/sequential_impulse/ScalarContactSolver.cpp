// Поштучный решатель проходов по касаниям (sequential_impulse/), как b3SolveContacts_Overflow у Box3D
// (contact_solver.c). Площадка собирается из касания и свойств тел (prepareScalar), решается теми же ядрами
// ContactKernel.hpp, что и восемь площадок в WideContactSolver, но на одной полосе (scalarPass), а её импульсы
// возвращаются в касание (storeScalarImpulses).
#include "ScalarContactSolver.hpp"
#include "ContactKernel.hpp"
#include "ContactMasses.hpp"
#include "dynamics/ContactNow.hpp"
#include "threads/FrameScheduler.hpp"

namespace kp {
namespace {

constexpr size_t kContactsPerJob = 32; // касаний на задание потоков при подготовке

// Оси, пределы трения, массы и инерции тел, входы точек — всё, что площадке нужно от касания и тел.
void fillPatch(Patch<float>& patch, const Contact& contact, const BodySolverData& a, const BodySolverData& b) {
    patch.normal = contact.normal;
    patch.tangent1 = tangentOf(patch.normal);
    patch.tangent2 = patch.tangent1.cross(patch.normal);
    patch.friction = contact.friction;
    patch.inverseInertiaA = a.inverseInertia;
    patch.inverseInertiaB = b.inverseInertia;
    patch.inverseMassA = a.inverseMass;
    patch.inverseMassB = b.inverseMass;
    for (size_t i = 0; i < contact.pointCount; ++i)
        static_cast<PointInput<float>&>(patch.points[i]) = contact.points[i];
}

// Касательный импульс хранится вектором в мире; площадка берёт его проекции на свои касательные.
void takeImpulses(ScalarContactConstraint& constraint, const Contact& contact, bool rolling) {
    const Patch<float>& patch = constraint.patch;
    ContactImpulses<float>& impulses = constraint.impulses;
    if (rolling) impulses.rolling = contact.rollingImpulse;
    impulses.normal = contact.impulse.normal;
    impulses.twist = contact.impulse.twist;
    impulses.tangent1 = patch.tangent1.dot(contact.impulse.tangent);
    impulses.tangent2 = patch.tangent2.dot(contact.impulse.tangent);
}

} // namespace

void prepareScalar(ContactList& list, const SubstepSettings& step, int index, int slot) {
    const Contact& contact = list.contacts[index];
    ScalarContactConstraint& constraint = list.scalarConstraints[slot] = {};
    constraint.a = contact.a();
    constraint.b = contact.b();
    constraint.pointCount = contact.pointCount;
    constraint.contactIndex = index;

    fillPatch(constraint.patch, contact, list.bodyData[constraint.a], list.bodyData[constraint.b]);
    prepareMasses(constraint.patch, float(constraint.pointCount), constraint.pointCount);
    const bool rolling = step.rollingResistance > 0;
    if (rolling) prepareRolling(constraint.patch);
    takeImpulses(constraint, contact, rolling);
}

void prepareScalarContacts(ContactList& list, const SubstepSettings& step) {
    list.scalarConstraints.resize(list.contacts.size());
    StageRunner{list.scheduler}.run(FrameStage::Pack, list.contacts.size(), kParallelContacts, kContactsPerJob,
                                    [&](size_t begin, size_t end) {
                                        for (size_t i = begin; i < end; ++i) prepareScalar(list, step, int(i), int(i));
                                    });
}

void scalarPass(ScalarContactConstraint& constraint, StepArray<BodyState>& states, const SubstepSettings& step,
                SolverPass pass) {
    withPass(pass, [&](auto phase) { scalarKernel<decltype(phase)::value>(constraint, states, step); });
}

void renewScalar(ContactList& list, const std::vector<Body>& bodies, const StepArray<BodyState>& states,
                 const SubstepSettings& step, int slot) {
    const ScalarContactConstraint& constraint = list.scalarConstraints[slot];
    if (!(constraint.drift > kMostDrift)) return;
    storeScalarImpulses(list, constraint);
    const int index = constraint.contactIndex;
    if (renewContact(list, size_t(index), bodies, states)) prepareScalar(list, step, index, slot);
}

void storeScalarImpulses(ContactList& list, const ScalarContactConstraint& constraint) {
    Contact& contact = list.contacts[constraint.contactIndex];
    const ContactImpulses<float>& impulses = constraint.impulses;
    const Patch<float>& patch = constraint.patch;
    contact.impulse = {impulses.normal, impulses.tangent1 * patch.tangent1 + impulses.tangent2 * patch.tangent2,
                       impulses.twist};
    contact.rollingImpulse = impulses.rolling;
}

} // namespace kp
