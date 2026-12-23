#include "ContactPoints.h"
#include "../collision/ReducePatch.h"
#include "../lanes/ContactMath.h"
#include "../solver/ContactConstraint.h"

#include <algorithm>
#include <limits>

namespace kp::boxstep {
namespace {

const ConvexShape& shapeOf(const Body& body, int part) { return body.parts ? *(*body.parts)[size_t(part)].shape : *body.shape; }

// Многогранник касается своей точкой; шар, капсула и бок цилиндра катятся, и точка касания по ним бежит.
bool pinsContactPoint(const ConvexShape& shape, Quaternion orientation, Vector3 normal)
{
    if (shape.hull()) return true;
    return shape.data().kind == ShapeKind::Cylinder && std::abs(orientation.rotate({0, 1, 0}).dot(normal)) > Real(0.7);
}

} // namespace

void takePatch(Contact& contact, const ContactPair& pair, const std::vector<Body>& bodies, const Contact* before)
{
    const Body &a = bodies[size_t(pair.a)], &b = bodies[size_t(pair.b)];
    const PatchIndices chosen = vertices(pair, bodies, before);
    contact.normal = narrow(pair.manifold.normal), contact.count = static_cast<unsigned char>(chosen.count);
    for (size_t k = 0; k < contact.count; ++k) {
        const ContactPoint& point = pair.manifold.points[size_t(chosen.ids[k])];
        const Vector3 middle = 0.5 * (point.onA + point.onB);
        contact.points[k] = {narrow(middle - a.position), narrow(middle - b.position), float(point.separation), 0};
        contact.features[k] = point.id;
    }
    contact.pinnedA = pinsContactPoint(shapeOf(a, pair.partA), a.partPose(pair.partA).orientation, pair.manifold.normal);
    contact.pinnedB = pinsContactPoint(shapeOf(b, pair.partB), b.partPose(pair.partB).orientation, pair.manifold.normal);
}

} // namespace kp::boxstep
