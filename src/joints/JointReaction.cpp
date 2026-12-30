#include "joints/JointReaction.hpp"
#include "joints/SingleFreedomJoint.hpp"

namespace kp {

JointReaction rowReaction(const std::vector<Bond>& rows, const std::vector<Real>& impulses, int substeps) {
    JointReaction reaction;
    reaction.known = !rows.empty() && rows.size() == impulses.size();
    if (!reaction.known) return reaction;
    for (size_t k = 0; k < rows.size(); ++k) {
        if (rows[k].idle) continue;
        const Real impulse = Real(substeps) * impulses[k];
        reaction.impulse -= impulse * rows[k].linear;
        reaction.angularImpulse -= impulse * rows[k].angularA;
        if (rows[k].driven || rows[k].soft || rows[k].oneSided) reaction.freedomImpulse += rows[k].side * impulse;
    }
    return reaction;
}

void addDrive(const Joint& joint, const std::vector<Body>& bodies, Real dt, JointReaction& reaction) {
    const SingleFreedomJoint* freedom = joint.singleFreedom();
    if (!reaction.known || !freedom || freedom->driveForce == 0) return;
    const Body& bodyA = bodies[joint.a];
    const Body& bodyB = bodies[joint.b];
    const Vector3 push = (dt * freedom->driveForce) * freedom->direction(bodyA, bodyB);
    reaction.freedomImpulse += dt * freedom->driveForce;
    if (freedom->angular()) {
        reaction.angularImpulse -= push;
        return;
    }
    reaction.impulse -= push; // ползун давит в точке anchorB (SingleFreedomJoint::applyDrive)
    reaction.angularImpulse -= (bodyB.pose().point(joint.anchorB) - bodyA.position).cross(push);
}

} // namespace kp
