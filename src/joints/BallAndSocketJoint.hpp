#pragma once
// Шаровое сочленение: точки сочленения двух тел совпадают, повороты свободны. Конус ограничивает наклон: главная ось
// тела b отходит от главной оси тела a не дальше coneHalfAngle. Кручение вокруг оси конус не ограничивает.

#include "joints/Joint.hpp"

namespace kp {

class BallAndSocketJoint final : public Joint {
public:
    // axis — ось конуса в мире; при создании она у обоих тел общая.
    BallAndSocketJoint(int a, const Body& bodyA, int b, const Body& bodyB, Vector3 anchor, Vector3 axis = {1, 0, 0})
        : Joint(a, bodyA, b, bodyB, anchor, axis) {}
    std::unique_ptr<Joint> clone() const override { return std::make_unique<BallAndSocketJoint>(*this); }

    Real coneHalfAngle = kPi; // рад: наибольший наклон; от π и дальше предела нет

    bool limited() const { return coneHalfAngle < kPi; }
    // Угол между главными осями тел, рад, от 0 до π.
    Real tilt(const Body& bodyA, const Body& bodyB) const;

    std::optional<TurnLock> pointLock() const override {
        return limited() ? std::nullopt : std::optional(TurnLock::none);
    }
    std::optional<LineLock> lineLock() const override {
        return limited() ? std::optional(LineLock::cone) : std::nullopt;
    }
    std::optional<LimitGap> limit(const Body& bodyA, const Body& bodyB) const override;

protected:
    void build(const Motion& motion, std::vector<Bond>& bonds) const override;
};

} // namespace kp
