// Общий поиск касаний отдаёт площадку из любого числа точек, а Contact вмещает четыре: здесь точки отбираются
// (ReducePatch.hpp), и их места пересчитываются в плечи до центров масс тел. Сюда приходят пары, которых не решили
// короткие пути: BoxPatch, FacetPatch, RoundVsHullPatch и RoundVsRoundPatch.

#include "ContactFromManifold.hpp"
#include "collision/contact_patch/ReducePatch.hpp"
#include "math/FloatLanes.hpp"

namespace kp {
namespace {

// Цилиндр стоит на торце, если косинус угла его оси с нормалью больше этого (угол меньше примерно 45°).
constexpr Real kStandsOnEnd = Real(0.7);

const ConvexShape& shapeOf(const Body& body, int part) { return body.parts ? *(*body.parts)[part].shape : *body.shape; }

// Многогранник и цилиндр на торце касаются своей точкой. Шар, капсула и бок цилиндра катятся, и точка касания
// бежит по ним.
bool isPointPinned(const ConvexShape& shape, Quaternion orientation, Vector3 normal) {
    if (shape.hull()) return true;
    const bool isCylinder = shape.data().kind == ShapeKind::Cylinder;
    return isCylinder && std::abs(orientation.rotate({0, 1, 0}).dot(normal)) > kStandsOnEnd;
}

// Номера точек площадки, которые идут в решатель; считаются в осях опорной грани, поэтому от мира не зависят.
PatchIndices choosePoints(const ContactPair& pair, const std::vector<Body>& bodies, const Contact* previous) {
    const ContactManifold& manifold = pair.manifold;
    PatchIndices chosen{{0, 1, 2, 3}, manifold.count};
    const auto idOf = [&](int i) { return manifold.points[i].id; };
    const auto gapOf = [&](int i) { return manifold.points[i].separation; };
    if (manifold.count <= 4 || reusePreviousChoice(previous, manifold.count, idOf, gapOf, chosen)) return chosen;

    const Transform reference = manifold.faceOnB ? bodies[pair.b].partPose(pair.partB)
                                                 : bodies[pair.a].partPose(pair.partA);
    const Float3 normal = toFloat(reference.localDirection(manifold.faceOnB ? -manifold.normal : manifold.normal));

    StepArray<reduction::CandidatePoint> points;
    points.reserve(size_t(manifold.count));
    for (int i = 0; i < manifold.count; ++i) {
        const ContactPoint& point = manifold.points[i];
        const Vector3 middle = 0.5 * (reference.localPoint(point.onA) + reference.localPoint(point.onB));
        points.push_back({toFloat(middle), float(point.separation), i});
    }
    return reduction::choose(points, normal);
}

} // namespace

void fillFromManifold(Contact& contact, const ContactPair& pair, const std::vector<Body>& bodies,
                      const Contact* previous) {
    const Body& a = bodies[pair.a];
    const Body& b = bodies[pair.b];
    const PatchIndices chosen = choosePoints(pair, bodies, previous);
    contact.normal = toFloat(pair.manifold.normal);
    contact.pointCount = static_cast<unsigned char>(chosen.pointCount);

    for (size_t k = 0; k < contact.pointCount; ++k) {
        const ContactPoint& point = pair.manifold.points[chosen.indices[k]];
        const Vector3 middle = 0.5 * (point.onA + point.onB);
        contact.points[k] = {toFloat(middle - a.position), toFloat(middle - b.position), float(point.separation)};
        contact.featureIds[k] = point.id;
    }

    const Vector3 normal = pair.manifold.normal;
    contact.pinnedA = isPointPinned(shapeOf(a, pair.partA), a.partPose(pair.partA).orientation, normal);
    contact.pinnedB = isPointPinned(shapeOf(b, pair.partB), b.partPose(pair.partB).orientation, normal);
}

} // namespace kp
