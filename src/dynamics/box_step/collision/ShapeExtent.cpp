#include <dynamics/box_step/ShapePairs.h>
#include <algorithm>

namespace kp {
namespace {
bool samePose(const Transform& a, const Transform& b) {
    return a.position.x == b.position.x && a.position.y == b.position.y && a.position.z == b.position.z &&
           a.orientation.w == b.orientation.w && a.orientation.x == b.orientation.x &&
           a.orientation.y == b.orientation.y && a.orientation.z == b.orientation.z;
}
Real innerRadius(const ConvexShape& shape, const ShapeData& data) {
    const auto* hull = shape.hull();
    if (!hull) return data.radius + std::min(data.halfLength,data.coreRadius);
    Real inside = hull->boundingRadius();
    for (const auto& face : hull->faces()) inside = std::min(inside,face.offset);
    return std::max(Real(0),inside)+data.radius;
}
} // namespace

bool ShapePairSearch::Extent::update(const ConvexShape* next, const Transform& placement) {
    const ShapeData data = next ? next->data() : ShapeData{};
    const ConvexHull* hull = next ? next->hull() : nullptr;
    const boxstep::PartCore form{hull, hull ? hull->facet.get() : nullptr, data.halfLength, data.coreRadius, data.radius};
    if (shape == next && core == form && samePose(local,placement)) return false;
    local = placement, shape = next, core = form;
    const Real radius = data.radius;
    if (!shape) { bounds = {}; inner = outer = 0; return true; }
    inner = innerRadius(*shape,data);
    outer = local.position.length()+data.boundingRadius+radius;
    const auto support = [&](Vector3 d) { return local.point(shape->support(local.localDirection(d))).dot(d)+radius; };
    bounds = {std::max(support({1,0,0}),support({-1,0,0})),std::max(support({0,1,0}),support({0,-1,0})),
              std::max(support({0,0,1}),support({0,0,-1}))};
    return true;
}

bool ShapePairSearch::Fixture::holds(const Body& body) const
{
    return shape == body.shape && parts == body.parts && samePose(pose, frameOf(body)) && placed == body.placed && samePose(placement, body.placement) &&
           filter.marks == body.filter.marks && filter.ignores == body.filter.ignores && filter.group == body.filter.group && friction == body.friction &&
           restitution == body.restitution;
}

void ShapePairSearch::Fixture::take(const Body& body)
{
    shape = body.shape, parts = body.parts, pose = frameOf(body), placement = body.placement, placed = body.placed, filter = body.filter;
    friction = body.friction, restitution = body.restitution;
}
} // namespace kp
