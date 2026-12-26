#pragma once

#include "collision/shapes/ConvexShape.hpp"
#include "collision/shapes/Support.hpp"

namespace kp {

// Цилиндр вдоль оси Y. rounding — радиус скругления рёбер; меньше kSharpestEdge он не бывает.
// Ядро — цилиндр, уменьшенный на rounding и по радиусу, и по высоте; вместе с радиусом скругления
// оно даёт цилиндр заданных размеров. Скругление — свойство детали, а не запас алгоритма: у
// настоящих деталей рёбра скруглены, и у такого цилиндра глубина проникновения известна точно,
// пока она меньше rounding.
class Cylinder final : public ConvexShape {
public:
    Cylinder(Real halfHeight, Real m_radius, Real rounding = 0) {
        // скругление не меньше kSharpestEdge (Support.hpp)
        const ShapeData core = cylinderData(halfHeight, m_radius, rounding);
        radius = core.radius;
        coreHalfHeight = core.halfLength;
        coreRadius = core.coreRadius;
    }
    // Самая далёкая точка — на окружности торца, в сторону направления.
    Vector3 support(Vector3 direction) const override { return cylinderSupport(coreRadius, coreHalfHeight, direction); }
    Real boundingRadius() const override {
        return sqrt(coreRadius * coreRadius + coreHalfHeight * coreHalfHeight) + radius;
    }
    ShapeData data() const override {
        return {ShapeKind::Cylinder, radius, coreHalfHeight, coreRadius, boundingRadius(), 0, 0};
    }

    std::optional<Flat> flatTowards(const Transform& pose, Vector3 towards) const override;
    Outline outlineOver(const Transform& pose, const Flat& flat) const override;
    Real rollingRadius(const Transform& pose, Vector3 towards) const override;
    std::optional<Tube> tubeTowards(const Transform& pose, Vector3 towards) const override;

    Real coreHalfHeight, coreRadius;
};

} // namespace kp
