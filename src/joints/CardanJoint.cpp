#include "joints/CardanJoint.hpp"

#include <stdexcept>

namespace kp {

CardanJoint::CardanJoint(int m_a, const Body& bodyA, int m_b, const Body& bodyB, Vector3 anchor, Vector3 axis,
                         Vector3 crossAxis) {
    a = m_a;
    b = m_b;
    anchorA = bodyA.pose().localPoint(anchor);
    anchorB = bodyB.pose().localPoint(anchor);
    // Оси сочленения в мире: x — вал, y — крестовина (её составляющая вдоль вала отброшена).
    const Vector3 x = (1 / axis.length()) * axis;
    const Vector3 across = crossAxis - crossAxis.dot(x) * x;
    // Условие записано через «не больше», чтобы отказать и осям с нулём или не числом внутри.
    if (!(across.length() > sqrt(kEpsilon) * crossAxis.length()))
        throw std::invalid_argument("cardan: two finite nonzero axes that are not parallel required");
    const Vector3 y = (1 / across.length()) * across;
    const Quaternion frame = Quaternion::fromAxes(x, y, x.cross(y));
    frameA = bodyA.orientation.conjugate() * frame;
    frameB = bodyB.orientation.conjugate() * frame;
}

// Крестовина: ось z тела b обязана оставаться перпендикулярной оси y тела a.
void CardanJoint::build(const Motion& m, std::vector<Bond>& bonds) const {
    for (int k = 0; k < 3; ++k) lockTravel(m, k, bonds);
    bonds.push_back(perpendicularLine(m, m.frameA.rotate({0, 1, 0}), m.frameB.rotate({0, 0, 1})));
}

} // namespace kp
