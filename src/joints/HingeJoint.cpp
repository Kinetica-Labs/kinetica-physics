#include "joints/HingeJoint.hpp"

namespace kp {

// Угол между осями y двух тел вокруг главной оси тела a.
Real HingeJoint::coordinate(const Body& bodyA, const Body& bodyB) const {
    const Quaternion inA = bodyA.orientation * frameA;
    const Quaternion inB = bodyB.orientation * frameB;
    const Vector3 yA = inA.rotate({0, 1, 0});
    const Vector3 zA = inA.rotate({0, 0, 1});
    const Vector3 yB = inB.rotate({0, 1, 0});
    return atan2(yB.dot(zA), yB.dot(yA));
}

void HingeJoint::build(const Motion& m, std::vector<Bond>& bonds) const {
    for (int k = 0; k < 3; ++k) lockTravel(m, k, bonds);
    lockTurnsAcrossAxis(m, bonds);
    addFreedomBonds(m, turnLine(m, 0), bonds);
}

} // namespace kp
