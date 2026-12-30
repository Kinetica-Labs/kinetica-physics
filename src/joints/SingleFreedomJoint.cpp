#include "joints/SingleFreedomJoint.hpp"

#include <algorithm>
#include <cmath>

namespace kp {

namespace {
constexpr Real kAtTarget = Real(1e-6); // рад или м: ближе к цели привод считает, что пришёл, и острову можно уснуть
} // namespace

void SingleFreedomJoint::prepareStep(const std::vector<Body>& bodies, Real dt) {
    if (!holdPosition || dt <= 0) return;
    Real away = std::max(lower, std::min(upper, drivePosition)) - coordinate(bodies);
    if (angular() && !limited()) away -= 2 * kPi * std::round(away / (2 * kPi));
    const Real fastest = abs(driveSpeed);
    m_approachSpeed = abs(away) > kAtTarget ? std::max(-fastest, std::min(fastest, away / dt)) : Real(0);
}

Vector3 SingleFreedomJoint::direction(const Body& bodyA, const Body&) const {
    return (bodyA.orientation * frameA).rotate({1, 0, 0});
}

// Телу b — момент или сила вдоль свободы, телу a — противоположные. Сила приложена к обоим в точке сочленения тела b,
// поэтому импульс и момент импульса пары не меняются.
void SingleFreedomJoint::applyDrive(std::vector<Body>& bodies, Real h) const {
    if (driveForce == 0) return;
    Body& bodyA = bodies[a];
    Body& bodyB = bodies[b];
    const Vector3 push = (h * driveForce) * direction(bodyA, bodyB);
    if (angular()) {
        if (!bodyB.hasInfiniteMass()) bodyB.angularMomentum += push;
        if (!bodyA.hasInfiniteMass()) bodyA.angularMomentum += -1 * push;
        return;
    }
    const Vector3 at = bodyB.pose().point(anchorB);
    applyImpulse(bodyB, push, at);
    applyImpulse(bodyA, -1 * push, at);
}

LimitGap SingleFreedomJoint::limitGap(const Body& bodyA, const Body& bodyB) const {
    return limitGapAt(coordinate(bodyA, bodyB));
}

LimitGap SingleFreedomJoint::limitGapAt(Real at) const {
    Real low = lower;
    Real high = upper;
    if (angular()) {
        low = std::max(low, -kHingeReach);
        high = std::min(high, kHingeReach);
    }
    return high - at < at - low ? LimitGap{high - at, -1} : LimitGap{at - low, 1};
}

void SingleFreedomJoint::addFreedomBonds(const Motion& m, const Bond& freedom, std::vector<Bond>& bonds) const {
    const bool placed = stiffness > 0 || damping > 0 || limited();
    addFreedomBonds(freedom, placed ? coordinate(*m.bodyA, *m.bodyB) : Real(0), bonds);
}

void SingleFreedomJoint::addFreedomBonds(const Bond& freedom, Real at, std::vector<Bond>& bonds) const {
    // Привод: связь вдоль свободы с заданной скоростью.
    if (hasMotor()) {
        Bond drive = freedom;
        drive.driven = true;
        drive.speed = motorSpeed();
        drive.strength = driveStrength;
        bonds.push_back(drive);
    }
    // Сухое трение: скорость «ноль», пока хватает силы трения.
    if (friction > 0) {
        Bond rub = freedom;
        rub.driven = true;
        rub.strength = friction;
        bonds.push_back(rub);
    }
    if (stiffness > 0 || damping > 0) {
        Bond spring = freedom;
        spring.soft = true;
        spring.stiffness = stiffness;
        spring.damping = damping;
        spring.stretch = at - restPosition;
        bonds.push_back(spring);
    }
    // Предел хода: та же линия, повёрнутая от предела в разрешённую сторону.
    if (limited()) {
        const LimitGap limit = limitGapAt(at);
        Bond stop = freedom;
        stop.linear = limit.side * stop.linear;
        stop.angularA = limit.side * stop.angularA;
        stop.angularB = limit.side * stop.angularB;
        stop.drift = limit.side * stop.drift;
        stop.oneSided = true;
        stop.side = limit.side;
        stop.gap = limit.gap;
        stop.idle = limit.gap > kLimitBand;
        bonds.push_back(stop);
    }
}

} // namespace kp
