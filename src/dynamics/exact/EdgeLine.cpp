#include "EdgeLine.hpp"

#include "collision/narrowphase/ClosestPoints.hpp"
#include "collision/narrowphase/TubeContact.hpp"

#include <algorithm>
#include <limits>
#include <optional>
#include <utility>

namespace kp {
namespace {

constexpr std::uint32_t kDeepest = 0x3000u;  // номер ближайшей точки, которой в площадке не нашлось
constexpr std::uint32_t kEdgeEnds = 0x4000u; // номера концов линии касания ребра: по два на ребро

// Ребро многогранника, проходящее через точку его поверхности point не дальше kContactDistance, —
// самое близкое по направлению к axis (оси тела многогранника); −1, если такого нет.
int edgeAlong(const ConvexHull& hull, Vector3 point, Vector3 axis) {
    int best = -1;
    Real aligned = 0;
    for (int e = 0; e < int(hull.edges().size()); ++e) {
        const ConvexHull::Edge& edge = hull.edges()[e];
        const Vector3 tail = hull.vertices()[edge.tail];
        const Vector3 along = hull.vertices()[edge.head] - tail;
        const Real t = std::min(std::max(along.dot(point - tail) / along.lengthSquare(), Real(0)), Real(1));
        const Real cosine = abs(along.dot(axis)) / along.length();
        if ((tail + t * along - point).lengthSquare() <= kContactDistance * kContactDistance && cosine > aligned) {
            best = e;
            aligned = cosine;
        }
    }
    return best;
}

Tube tubeOf(const ConvexHull& hull, const Transform& pose, int edge) {
    const Vector3 tail = pose.point(hull.vertices()[hull.edges()[edge].tail]);
    const Vector3 head = pose.point(hull.vertices()[hull.edges()[edge].head]);
    const Real length = (head - tail).length();
    return {Real(0.5) * (tail + head), (1 / length) * (head - tail), length / 2, hull.radius};
}

// Та же площадка, если смотреть от другого тела пары.
void turnOver(ContactManifold& manifold) {
    manifold.normal = -1 * manifold.normal;
    manifold.faceOnB = !manifold.faceOnB;
    std::swap(manifold.roundA, manifold.roundB);
    for (ContactPoint& point : manifold.points) std::swap(point.onA, point.onB);
}

// Площадка found — от многогранника к круглому телу. Зазоры концов меряются от оси круглого
// тела до ребра: у ребра, лежащего косо, они завышены, и далёкий конец в площадку не попадает.
// С зазором от ребра до оси в таблице случаев 764 нарушения вместо 755.
void spanEdgeLine(ContactManifold& found, const Body& sharp, const Body& round, Real margin) {
    const std::optional<Tube> tube = round.shape->tubeTowards(round.shapePose(), -1 * found.normal);
    if (!tube) return;
    const ConvexHull& hull = *sharp.shape->hull();
    const Transform pose = sharp.shapePose();
    const int edge = edgeAlong(hull, pose.localPoint(found.points[0].onA), pose.localDirection(tube->axis));
    if (edge < 0) return;
    const ContactManifold line = TubeContact::along(found, tubeOf(hull, pose, edge), *tube, margin,
                                                    kEdgeEnds + 2 * std::uint32_t(edge));
    // На конце капсулы оба конца участка — одна точка: это качение по шару, а не линия.
    if (line.count > 1 &&
        (line.points[0].onA - line.points[1].onA).lengthSquare() > kContactDistance * kContactDistance)
        found = line;
}

} // namespace

void spanEdgeLines(std::vector<ContactPair>& pairs, const std::vector<Body>& bodies) {
    for (ContactPair& pair : pairs) {
        // Ноль — ядра перекрылись, направления касания нет; у вошедших
        // на микроны ядра разделены, а зазор отрицательный.
        if (pair.manifold.count != 1 || pair.manifold.onFace || pair.distance == 0) continue;
        const Body a = bodies[pair.a].part(pair.partA);
        const Body b = bodies[pair.b].part(pair.partB);
        const bool sharpA = a.shape->hull() != nullptr;
        const bool sharpB = b.shape->hull() != nullptr;
        if (sharpA == sharpB) continue;
        if (sharpB) turnOver(pair.manifold);
        spanEdgeLine(pair.manifold, sharpA ? a : b, sharpA ? b : a, kContactDistance + pair.reach);
        if (sharpB) turnOver(pair.manifold);
    }
}

void addDeepestPoints(std::vector<ContactPair>& pairs, const std::vector<Body>& bodies) {
    for (ContactPair& pair : pairs) {
        if (!pair.manifold.onFace || pair.distance == 0 || pair.distance > kContactDistance) continue;
        const Body a = bodies[pair.a].part(pair.partA);
        const Body b = bodies[pair.b].part(pair.partB);
        if ((a.shape->hull() != nullptr) == (b.shape->hull() != nullptr)) continue;
        Real least = std::numeric_limits<Real>::infinity();
        for (const ContactPoint& point : pair.manifold.points) least = std::min(least, point.separation);
        if (least < pair.distance + kOverlap / 10) continue;
        const ClosestPoints gap = closestPoints(*a.shape, a.shapePose(), *b.shape, b.shapePose());
        if (!gap.coresOverlap) pair.manifold.add({gap.onA, gap.onB, gap.distance, kDeepest});
    }
}

} // namespace kp
