#include "joints/BallAndSocketJoint.hpp"

namespace kp {

namespace {
constexpr Real kParallelSine = Real(1e-9); // синус угла между осями: при меньшем направления наклона нет
} // namespace

Real BallAndSocketJoint::tilt(const Body& bodyA, const Body& bodyB) const {
    const Vector3 axisA = (bodyA.orientation * frameA).rotate({1, 0, 0});
    const Vector3 axisB = (bodyB.orientation * frameB).rotate({1, 0, 0});
    return atan2(axisA.cross(axisB).length(), axisA.dot(axisB));
}

std::optional<LimitGap> BallAndSocketJoint::limit(const Body& bodyA, const Body& bodyB) const {
    if (!limited()) return std::nullopt;
    return LimitGap{coneHalfAngle - tilt(bodyA, bodyB), -1};
}

// Предел наклона: зазор g = coneHalfAngle − θ, dθ/dt = n · (ω_b − ω_a), где n — направление x_a × x_b.
// dn/dt = (c' − n (n · c')) / |c|, c = x_a × x_b.
void BallAndSocketJoint::build(const Motion& m, std::vector<Bond>& bonds) const {
    for (int k = 0; k < 3; ++k) lockTravel(m, k, bonds);
    if (!limited()) return;

    const Vector3 axisA = m.frameA.rotate({1, 0, 0});
    const Vector3 axisB = m.frameB.rotate({1, 0, 0});
    const Vector3 across = axisA.cross(axisB);
    const Real sine = across.length();
    Vector3 n = m.frameA.rotate({0, 0, 1});
    Vector3 turning;
    if (sine > kParallelSine) {
        n = (1 / sine) * across;
        const Vector3 change = m.wa.cross(axisA).cross(axisB) + axisA.cross(m.wb.cross(axisB));
        turning = (1 / sine) * (change - n.dot(change) * n);
    }
    const Real drift = -(n.dot(m.spinUpB - m.spinUpA) + turning.dot(m.wb - m.wa));
    Bond stop{a, b, {}, -1 * n, -1 * n, 0, drift};
    stop.oneSided = true;
    stop.gap = coneHalfAngle - atan2(sine, axisA.dot(axisB));
    stop.idle = stop.gap > kLimitBand;
    bonds.push_back(stop);
}

} // namespace kp
