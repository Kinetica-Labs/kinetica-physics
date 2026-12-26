#include "joints/TetherJoint.hpp"

namespace kp {

TetherJoint::TetherJoint(int m_a, const Body& bodyA, int m_b, const Body& bodyB, Vector3 pointA, Vector3 pointB,
                         Real m_stiffness, Real m_damping)
    : Joint(m_a, bodyA, m_b, bodyB, pointB), stiffness(m_stiffness), damping(m_damping) {
    anchorA = bodyA.pose().localPoint(pointA);
}

void TetherJoint::prepareStep(const std::vector<Body>& bodies, Real) {
    const Vector3 pointA = bodies[a].pose().point(anchorA);
    const Vector3 pointB = bodies[b].pose().point(anchorB);
    const Vector3 parting = pointVelocity(bodies[b], pointB) - pointVelocity(bodies[a], pointA);
    const Real force = (stiffness * (pointB - pointA) + damping * parting).length();
    m_yield = force > maxForce ? maxForce / force : Real(1);
    m_tension = m_yield * force;
}

void TetherJoint::build(const Motion& m, std::vector<Bond>& bonds) const {
    if (!holds()) return;
    for (int k = 0; k < 3; ++k) {
        Bond spring = travelLine(m, k);
        spring.soft = true;
        spring.stiffness = activeStiffness();
        spring.damping = activeDamping();
        spring.stretch = spring.error;
        spring.error = 0;
        bonds.push_back(spring);
    }
}

} // namespace kp
