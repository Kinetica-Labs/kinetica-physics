#include "body/Body.hpp"

#include "body/MassFrame.hpp"

#include <utility>

namespace kp {
namespace {

template<class Shape> Body bodyOf(Shape shape, const MassProperties& mass, Vector3 position) {
    Body body;
    body.shape = std::make_shared<Shape>(std::move(shape));
    body.mass = mass;
    body.position = position;
    return body;
}

} // namespace

Body Body::box(Vector3 halfExtents, Real density, Vector3 position) {
    return bodyOf(ConvexHull::box(halfExtents), MassProperties::box(halfExtents, density), position);
}

Body Body::sphere(Real radius, Real density, Vector3 position) {
    return bodyOf(Sphere(radius), MassProperties::sphere(radius, density), position);
}

Body Body::capsule(Real halfLength, Real radius, Real density, Vector3 position) {
    return bodyOf(Capsule(halfLength, radius), MassProperties::capsule(halfLength, radius, density), position);
}

Body Body::cylinder(Real halfHeight, Real radius, Real density, Vector3 position, Real rounding) {
    return bodyOf(Cylinder(halfHeight, radius, rounding), MassProperties::cylinder(halfHeight, radius, density),
                  position);
}

Body Body::hull(const std::vector<Vector3>& points, Real density, Vector3 position) {
    const ConvexHull model = ConvexHull::fromPoints(points);
    const MassFrame mass = MassFrame::of(model, density);
    // Форма переводится в оси тела: начало в центре масс, оси — главные.
    std::vector<Vector3> vertices;
    for (Vector3 v : model.vertices()) vertices.push_back(mass.frame.localPoint(v));
    std::vector<std::vector<int>> loops;
    for (const ConvexHull::Face& face : model.faces()) loops.push_back(face.loop);
    Body body = bodyOf(ConvexHull(std::move(vertices), loops), mass.mass, position + mass.frame.position);
    body.orientation = mass.frame.orientation;
    return body;
}

Body Body::part(int index) const {
    if (!parts) return *this;
    Body piece = *this;
    piece.shape = (*parts)[index].shape;
    piece.placement = (*parts)[index].placement;
    piece.placed = true;
    piece.parts = nullptr;
    return piece;
}

Body Body::withoutShape() const {
    Body copy;
    static_cast<MotionState&>(copy) = *this;
    copy.friction = friction;
    copy.restitution = restitution;
    copy.filter = filter;
    copy.linearDamping = linearDamping;
    copy.angularDamping = angularDamping;
    copy.airDrag = airDrag;
    copy.force = force;
    copy.torque = torque;
    copy.allowFastRotation = allowFastRotation;
    return copy;
}

} // namespace kp
