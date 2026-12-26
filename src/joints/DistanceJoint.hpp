#pragma once
// Жёсткая невесомая тяга. Фиксирует расстояние между двумя точками, повороты тел свободны.
#include "joints/Joint.hpp"

namespace kp {
class DistanceJoint final : public Joint {
public:
    // Точки в мировых координатах. Длина тяги равна их расстоянию при сборке, м.
    DistanceJoint(int a, const Body& bodyA, int b, const Body& bodyB, Vector3 pointA, Vector3 pointB);
    std::unique_ptr<Joint> clone() const override { return std::make_unique<DistanceJoint>(*this); }
    std::optional<LineLock> lineLock() const override { return LineLock::length; }
    Real length() const { return m_length; }

protected:
    void build(const Motion& motion, std::vector<Bond>& bonds) const override;

private:
    Real m_length;
    Vector3 m_initialAxisA; // направление в теле A, если после перемещения точки совпали
};
} // namespace kp
