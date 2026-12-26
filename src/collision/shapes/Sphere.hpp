#pragma once

#include "collision/shapes/ConvexShape.hpp"

namespace kp {

// Ядро шара.
class Sphere final : public ConvexShape {
public:
    explicit Sphere(Real r) { radius = r; }
    Vector3 support(Vector3) const override { return {}; }
    Real boundingRadius() const override { return radius; }
    ShapeData data() const override { return {ShapeKind::Point, radius, 0, 0, boundingRadius(), 0, 0}; }
};

} // namespace kp
