#include "joints/SliderJoint.hpp"

namespace kp {

// Ход: расстояние между точками сочленения двух тел вдоль главной оси тела a.
Real SliderJoint::coordinate(const Body& bodyA, const Body& bodyB) const {
    return (bodyA.orientation * frameA)
        .rotate({1, 0, 0})
        .dot(bodyB.pose().point(anchorB) - bodyA.pose().point(anchorA));
}

void SliderJoint::build(const Motion& m, std::vector<Bond>& bonds) const {
    for (int k = 1; k < 3; ++k) lockTravel(m, k, bonds);
    Bond freedom = travelLine(m, 0);
    freedom.error = 0;
    lockAllTurns(m, bonds);
    addFreedomBonds(m, freedom, bonds);
}

} // namespace kp
