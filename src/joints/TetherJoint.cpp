#include "joints/TetherJoint.hpp"

namespace kp {

TetherJoint::TetherJoint(int m_a, const Body& bodyA, int m_b, const Body& bodyB, Vector3 pointA, Vector3 pointB,
                         Real m_stiffness, Real m_damping)
    : Joint(m_a, bodyA, m_b, bodyB, pointB), stiffness(m_stiffness), damping(m_damping) {
    anchorA = bodyA.pose().localPoint(pointA);
}

void TetherJoint::build(const Motion& m, std::vector<Bond>& bonds) const {
    if (!holds()) return;
    for (int k = 0; k < 3; ++k) {
        Bond spring = travelLine(m, k);
        spring.soft = true;
        spring.stiffness = stiffness;
        spring.damping = damping;
        spring.stretch = spring.error;
        spring.error = 0;
        bonds.push_back(spring);
    }
}

} // namespace kp
