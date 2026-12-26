// Форма части тела и запись о неподвижном теле для PartPlacement: размеры части вокруг начала осей тела и
// сверка записи с телом.

#include "PartPlacement.hpp"

#include <algorithm>

namespace kp {
namespace {

bool samePose(const Transform& a, const Transform& b) {
    return a.position.x == b.position.x && a.position.y == b.position.y && a.position.z == b.position.z &&
           a.orientation.w == b.orientation.w && a.orientation.x == b.orientation.x &&
           a.orientation.y == b.orientation.y && a.orientation.z == b.orientation.z;
}

// Радиус шара, который помещается внутри формы вокруг начала её осей, м. У многогранника это расстояние до
// ближайшей грани, у тела вращения — меньшее из полудлины и радиуса ядра; к обоим прибавляется скругление.
Real innerRadius(const ConvexShape& shape, const ShapeData& data) {
    const ConvexHull* hull = shape.hull();
    if (!hull) return data.radius + std::min(data.halfLength, data.coreRadius);

    Real nearestFace = hull->boundingRadius();
    for (const auto& face : hull->faces()) nearestFace = std::min(nearestFace, face.offset);
    return std::max(Real(0), nearestFace) + data.radius;
}

} // namespace

bool PartShape::update(const ConvexShape* next, const Transform& placement) {
    const ShapeData data = next ? next->data() : ShapeData{};
    const ConvexHull* hull = next ? next->hull() : nullptr;
    const PartCore nextCore{hull, hull ? hull->facet.get() : nullptr, data.halfLength, data.coreRadius, data.radius};
    if (shape == next && core == nextCore && samePose(local, placement)) return false;

    local = placement;
    shape = next;
    core = nextCore;
    if (!shape) {
        halfExtents = {};
        inscribedRadius = 0;
        return true;
    }
    inscribedRadius = innerRadius(*shape, data);

    const auto reachAlong = [&](Vector3 direction) {
        return local.point(shape->support(local.localDirection(direction))).dot(direction) + data.radius;
    };
    halfExtents = {std::max(reachAlong({1, 0, 0}), reachAlong({-1, 0, 0})),
                   std::max(reachAlong({0, 1, 0}), reachAlong({0, -1, 0})),
                   std::max(reachAlong({0, 0, 1}), reachAlong({0, 0, -1}))};
    return true;
}

bool PartPlacement::FixedBodySnapshot::matches(const Body& body) const {
    return shape == body.shape && parts == body.parts && samePose(pose, frameOf(body)) && placed == body.placed &&
           samePose(placement, body.placement) && filter.marks == body.filter.marks &&
           filter.ignores == body.filter.ignores && filter.group == body.filter.group && friction == body.friction &&
           restitution == body.restitution;
}

void PartPlacement::FixedBodySnapshot::capture(const Body& body) {
    shape = body.shape;
    parts = body.parts;
    pose = frameOf(body);
    placement = body.placement;
    placed = body.placed;
    filter = body.filter;
    friction = body.friction;
    restitution = body.restitution;
}

} // namespace kp
