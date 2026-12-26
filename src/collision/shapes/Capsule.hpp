#pragma once

#include "collision/shapes/ConvexShape.hpp"
#include "collision/shapes/Support.hpp"

namespace kp {

// Ядро капсулы: отрезок вдоль оси Y от −halfLength до +halfLength.
class Capsule final : public ConvexShape {
public:
    Capsule(Real m_halfLength, Real r) : halfLength(m_halfLength) { radius = r; }
    Vector3 support(Vector3 direction) const override { return segmentSupport(halfLength, direction); }
    Real boundingRadius() const override { return halfLength + radius; }
    ShapeData data() const override { return {ShapeKind::Segment, radius, halfLength, 0, boundingRadius(), 0, 0}; }
    Outline outlineOver(const Transform& pose, const Flat& flat) const override;
    std::optional<Tube> tubeTowards(const Transform& pose, Vector3 towards) const override;
    Real halfLength;
};

} // namespace kp
