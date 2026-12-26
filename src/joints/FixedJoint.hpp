#pragma once
// Жёсткое сочленение: тела скреплены, ни одной свободы.

#include "joints/Joint.hpp"

namespace kp {

class FixedJoint final : public Joint {
public:
    FixedJoint(int a, const Body& bodyA, int b, const Body& bodyB, Vector3 anchor)
        : Joint(a, bodyA, b, bodyB, anchor) {}
    std::unique_ptr<Joint> clone() const override { return std::make_unique<FixedJoint>(*this); }
    std::optional<TurnLock> pointLock() const override { return TurnLock::all; }

protected:
    void build(const Motion& m, std::vector<Bond>& bonds) const override {
        for (int k = 0; k < 3; ++k) lockTravel(m, k, bonds);
        lockAllTurns(m, bonds);
    }
};

} // namespace kp
