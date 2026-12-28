#pragma once
// Карданное сочленение: вал axis и крестовина cross; кручение вала передаётся, два поворота свободны.
// Оси обязаны быть разными: параллельным, нулевым и нечисловым конструктор отказывает (std::invalid_argument).

#include "joints/Joint.hpp"

namespace kp {

class CardanJoint final : public Joint {
public:
    CardanJoint(int a, const Body& bodyA, int b, const Body& bodyB, Vector3 anchor, Vector3 axis, Vector3 cross);
    std::optional<LineLock> lineLock() const override { return LineLock::cross; }

protected:
    void build(const Motion& motion, std::vector<Bond>& bonds) const override;
};

} // namespace kp
