#pragma once
// Цилиндрическое сочленение: поворот вокруг главной оси и перемещение вдоль неё.

#include "joints/Joint.hpp"

namespace kp {

class CylindricalJoint final : public Joint {
public:
    CylindricalJoint(int a, const Body& bodyA, int b, const Body& bodyB, Vector3 anchor, Vector3 axis)
        : Joint(a, bodyA, b, bodyB, anchor, axis) {}
    std::unique_ptr<Joint> clone() const override { return std::make_unique<CylindricalJoint>(*this); }
    std::optional<LineLock> lineLock() const override { return LineLock::axis; }

protected:
    void build(const Motion& m, std::vector<Bond>& bonds) const override {
        for (int k = 1; k < 3; ++k) lockTravel(m, k, bonds);
        lockTurnsAcrossAxis(m, bonds);
    }
};

} // namespace kp
