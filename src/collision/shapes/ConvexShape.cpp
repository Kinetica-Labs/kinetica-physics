#include "collision/shapes/ConvexShape.hpp"
#include "collision/shapes/ConvexHull.hpp"

#include "collision/shapes/Flat.hpp"
#include "Outline.hpp"
#include "Tube.hpp"
#include "math/FloatLanes.hpp"
#include <algorithm>

namespace kp {

const Vector3* ConvexShape::coreVertices() const { return hull() ? hull()->vertices().data() : nullptr; }

bool ConvexShape::hasPointCore() const { return kp::hasPointCore(data(), coreVertices()); }

Vector3 ConvexShape::coreExtents() const {
    const auto along = [&](Vector3 axis) { return std::max(axis.dot(support(axis)), -axis.dot(support(-1 * axis))); };
    return {along({1, 0, 0}), along({0, 1, 0}), along({0, 0, 1})};
}

// Тень ядра — выпуклый многоугольник из самых дальних точек по kSides направлениям поперёк потока: его площадь A
// складывается из треугольников, периметр P — из сторон. Скругление r расширяет тень во все стороны: A + P r + π r².
// Так шар даёт π r², капсула сбоку — 2 r L + π r². У брусков и многогранников с немногими гранями ответ точный, круглый
// торец цилиндра меньше настоящего на 0,6 %: круг заменён многоугольником из kSides сторон.
Real ConvexShape::shadowArea(Vector3 direction) const {
    constexpr int kSides = 32;
    const Vector3 right = tangentOf(direction);
    const Vector3 up = direction.cross(right);
    const auto farthest = [&](int side) {
        const SinCos turn = evenTurn(side, kSides);
        return support(turn.cos * right + turn.sin * up);
    };

    const Vector3 first = farthest(0);
    Vector3 previous = first;
    Real area = 0;
    Real perimeter = 0;
    for (int side = 1; side <= kSides; ++side) {
        const Vector3 next = side < kSides ? farthest(side) : first;
        area += Real(0.5) * direction.dot((previous - first).cross(next - first));
        perimeter += direction.cross(next - previous).length();
        previous = next;
    }
    return area + perimeter * radius + kPi * radius * radius;
}

std::optional<Flat> ConvexShape::flatTowards(const Transform&, Vector3) const { return std::nullopt; }

Outline ConvexShape::outlineOver(const Transform& pose, const Flat&) const {
    Outline outline;
    outline.rounding = radius;
    outline.points = {pose.position};
    return outline;
}

Real ConvexShape::rollingRadius(const Transform&, Vector3) const { return radius; }

std::optional<Tube> ConvexShape::tubeTowards(const Transform&, Vector3) const { return std::nullopt; }

} // namespace kp
