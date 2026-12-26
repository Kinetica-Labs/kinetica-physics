#pragma once
// Три рычага по метру с грузами 1, 100 и 1000 кг на моторах положения. Каждые две секунды цель меняется с +0,5 на
// −0,5 рад и обратно; рычаги идут к ней 1 рад/с, а потом стоят. Груз угла не меняет, поэтому все три идут вровень.
#include "world/World.hpp"
#include "world/WorldJoints.hpp"

#include <algorithm>
#include <cmath>

namespace position_motors {
using kp::Real;
constexpr double kTarget = 0.5, kSpeed = 1, kHalfPeriod = 2; // рад, рад/с, с
constexpr Real kLength = 1, kGravity = Real(9.81);
constexpr Real kLoads[] = {1, 100, 1000};                       // кг
constexpr Real kHalfSizes[] = {Real(0.04), Real(0.09), Real(0.16)}; // м: чем тяжелее груз, тем он крупнее
constexpr Real kSpareStrength = 20;                             // во столько раз мотор сильнее веса груза

inline kp::World build() {
    kp::World world;
    world.gravity = {0, -kGravity, 0};
    const auto base = world.addBody(kp::Body::box({Real(0.05), Real(0.05), Real(0.8)}, 0));
    for (int i = 0; i < 3; ++i) {
        const Real z = Real(0.6) * Real(i - 1), half = kHalfSizes[i];
        kp::Body arm = kp::Body::box({kLength / 2, Real(0.03), Real(0.03)}, 1000, {kLength / 2, 0, z});
        kp::Body load = kp::Body::box({half, half, half}, kLoads[i] / (8 * half * half * half), {kLength, 0, z});
        arm.filter.group = load.filter.group = 1;
        const Real weight = kGravity * (kLoads[i] + 1 / arm.mass.inverseMass);
        const auto armId = world.addBody(arm);
        const auto loadId = world.addBody(load);
        kp::HingeJoint& motor = kp::addHinge(world, base, armId, {0, 0, z}, {0, 0, 1});
        motor.holdPosition = true;
        motor.driveSpeed = Real(kSpeed);
        motor.driveStrength = kSpareStrength * weight * kLength;
        kp::addWeld(world, armId, loadId, {kLength, 0, z});
    }
    return world;
}

inline double targetAt(double time) {
    return static_cast<long long>(time / kHalfPeriod + 1e-9) % 2 ? -kTarget : kTarget;
}

inline void drive(kp::World& world, double time) {
    for (size_t i = 0; i < 3; ++i) world.joint<kp::HingeJoint>(2 * i).drivePosition = Real(targetAt(time));
}

// Угол рычага с грузом 1000 кг, градусы.
inline double heavyAngle(const kp::World& world) {
    const auto& motor = static_cast<const kp::HingeJoint&>(world.joints()[4]);
    return 180 / double(kp::kPi) * double(motor.coordinate(world.bodies()));
}

inline double exactAngle(double time) {
    const double target = targetAt(time), sincePush = std::fmod(time + 1e-9, kHalfPeriod);
    const double from = time < kHalfPeriod ? 0 : -target;
    const double way = std::min(kSpeed * sincePush, std::abs(target - from));
    return 180 / double(kp::kPi) * (from + (target > from ? way : -way));
}
} // namespace position_motors
