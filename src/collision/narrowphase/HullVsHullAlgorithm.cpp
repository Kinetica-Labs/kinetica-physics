#include "collision/narrowphase/HullVsHullAlgorithm.hpp"

#include "ClipBuffers.hpp"
#include "WideHullAxes.hpp"
#include "Sat.hpp"
#include "TransformedHull.hpp"
#include "math/FloatLanes.hpp"
#include "memory/StepMemory.hpp"

namespace kp {
namespace {

// Пара многогранников в осях тела A. Память поиска возвращается в запас вместе с парой: следующая берёт ту же, ещё
// горячую. Ответ, ContactManifold, в запасе не лежит.
struct HullPair {
    const StepMemory::Scope scope; // первым: тела ниже берут память уже из него
    const TransformedHull hullA, hullB;
    const Transform& toWorld;
    const TransformedView& a = hullA.view;
    const TransformedView& b = hullB.view;

    HullPair(const ConvexHull& a, const Transform& poseA, const ConvexHull& b, const Transform& poseB)
        : hullA(a), hullB(b, poseA.relative(poseB)), toWorld(poseA) {}

    void setAxis(const SeparatingAxis& axis, ContactManifold& manifold) const {
        manifold.normal = toWorld.direction(axis.normal);
        manifold.onFace = axis.kind != SeparatingAxis::Kind::EdgePair;
        manifold.faceOnB = axis.kind == SeparatingAxis::Kind::FaceB;
    }
    // Куда поиск складывает точки: из осей A — в мир.
    auto addTo(ContactManifold& manifold) const {
        return [this, &manifold](Vector3 onA, Vector3 onB, Real separation, std::uint32_t id) {
            manifold.add({toWorld.point(onA), toWorld.point(onB), separation, id});
        };
    }
};

// Запасная точка контакта: самая глубокая вершина вошедшего тела вдоль оси.
//
// Нужна, когда тела вошли друг в друга глубже запаса boundary, а обрезка по контуру опорной грани не оставила ни одной
// точки: контакт у края грани. Без точки такую пару ничто не расталкивало бы. Зазор вершины равен зазору оси, поэтому
// тела расходятся по оси наименьшего проникновения. У призмы рельефа (outerFace) контакт идёт только через наружную
// грань, и запасной точки нет.
void addDeepestVertex(const HullPair& pair, const SeparatingAxis& axis, ContactManifold& manifold) {
    const clip::BodyFace reference = clip::referenceFace(pair.a, pair.b, axis);
    const TransformedView& incident = axis.kind == SeparatingAxis::Kind::FaceB ? pair.a : pair.b;
    const int deepest = hullSupportVertex(incident.vertices, incident.shape.vertexCount, -reference.normal());
    const Vector3 vertex = incident.vertices[deepest];
    clip::addOverFace(axis, vertex, reference.heightOf(vertex), clip::vertexId(deepest), pair.addTo(manifold));
}

// При равенстве зазоров в пределах округления — грань A: иначе у
// зеркальных пар частей оси разные, и ровный удар закручивает тело.
SeparatingAxis bestFaceAxis(const TransformedView& a, const TransformedView& b, Real margin) {
    const Real tie = sat::axisRoundoff(a, b);
    const sat::FaceChoice ofA = sat::faceAxis(a, b, tie);
    const SeparatingAxis onA{SeparatingAxis::Kind::FaceA, ofA.gap, a.normals[ofA.face], ofA.face, 0};
    if (ofA.gap > margin) return onA;

    const sat::FaceChoice ofB = sat::faceAxis(b, a, tie);
    if (ofA.gap >= ofB.gap - tie) return onA;
    return {SeparatingAxis::Kind::FaceB, ofB.gap, -b.normals[ofB.face], 0, ofB.face};
}

// Общая нормаль двух рёбер проходит через оба, а не через их продолжения, — контакт в одной точке, на этой нормали.
void replaceByEdgeContact(const HullPair& pair, const SeparatingAxis& edge, ContactManifold& manifold) {
    const HullEdge& ea = pair.a.shape.edges[edge.featureA];
    const HullEdge& eb = pair.b.shape.edges[edge.featureB];
    const Vector3 p = pair.a.vertices[ea.tail];
    const Vector3 q = pair.b.vertices[eb.tail];
    Vector3 onA, onB;
    if (!clip::closestWithinEdges(p, pair.a.vertices[ea.head] - p, q, pair.b.vertices[eb.head] - q, onA, onB)) return;
    manifold.points.clear();
    pair.setAxis(edge, manifold);
    pair.addTo(manifold)(onA, onB, edge.normal.dot(onB - onA), clip::edgePairId(edge));
}

// Поиск оси: по восемь чисел за команду, если процессор и размер тел это позволяют.
struct AxisSearch {
    const TransformedView& a;
    const TransformedView& b;
    const SeparatingAxisCache& prior;
    bool wide = cpuHasWideLanes() && wideaxes::supported(a.shape, b.shape);

    SeparatingAxis faces(Real margin) const {
        return wide ? wideaxes::faces(a, b, margin, prior) : bestFaceAxis(a, b, margin);
    }
    SeparatingAxis edges(SeparatingAxis face, Real floor, Real margin) const {
        return wide ? wideaxes::edges(a, b, face, floor, margin, prior)
                    : findEdgeAbove(a, b, face, floor, margin, prior);
    }
};

// Обрезка грани. distance — верхняя граница зазора любой оси, м: расстояние между телами, у вошедших друг в друга —
// ноль. По ней отбрасываются оси пар рёбер, которые не могут победить; бесконечность — расстояние не известно.
template<bool adjacent>
ContactManifold clipPair(const HullPair& pair, Real margin, Real boundary, Real distance) {
    ContactManifold manifold;
    const AxisScan scan = scanAxes(pair.a, pair.b, boundary, distance);
    if (scan.largestGap > margin) return manifold; // любая такая ось разделяет тела, даже ось закрытой грани
    const ClipBuffers buffers(clipCapacity(pair.a.shape, pair.b.shape));
    const std::optional<SeparatingAxis> axis =
        clip::settleAxis(scan, pair.a, pair.b, margin, boundary, buffers.scratch);
    if (!axis) return manifold;

    pair.setAxis(*axis, manifold);
    clip::contactPoints<adjacent>(pair.a, pair.b, *axis, margin, boundary, buffers.scratch, pair.addTo(manifold));
    const bool isPrism = pair.a.shape.outerFace >= 0 || pair.b.shape.outerFace >= 0;
    if (manifold.count == 0 && axis->separation < -boundary && manifold.onFace && !isPrism)
        addDeepestVertex(pair, *axis, manifold);
    return manifold;
}

Real distanceBound(const ClosestPoints& closest) { return closest.coresOverlap ? Real(0) : closest.distance; }

} // namespace

ContactManifold HullVsHullAlgorithm::clipFaces(const ConvexHull& a, const Transform& poseA, const ConvexHull& b,
                                               const Transform& poseB, Real margin, Real boundary) {
    return clipPair<true>({a, poseA, b, poseB}, margin, boundary, std::numeric_limits<Real>::infinity());
}

ContactManifold HullVsHullAlgorithm::prismPatch(const ConvexHull& a, const Transform& poseA, const ConvexHull& b,
                                                const Transform& poseB, const ClosestPoints& closest, Real margin,
                                                Real boundary) {
    return clipPair<false>({a, poseA, b, poseB}, margin, boundary, distanceBound(closest));
}

// Выбор между гранью и парой конечных рёбер — как в Box3D, convex_manifold.c:1528–1596.
ContactManifold HullVsHullAlgorithm::incidentPatch(const ConvexHull& a, const Transform& poseA, const ConvexHull& b,
                                                   const Transform& poseB, Real margin, SeparatingAxis& axis,
                                                   const SeparatingAxisCache& prior) {
    constexpr Real kOnEdge = Real(1e-6);        // доля радиуса меньшего тела: вершина ближе к краю чужой грани — на нём
    constexpr Real kEdgeTolerance = Real(0.005); // м, B3_LINEAR_SLOP
    const HullPair pair(a, poseA, b, poseB);
    const AxisSearch search{pair.a, pair.b, prior};
    ContactManifold manifold;
    axis = search.faces(margin);
    if (axis.separation > margin) return manifold;

    pair.setAxis(axis, manifold);
    const ClipBuffers buffers(clipCapacity(pair.a.shape, pair.b.shape));
    const Real boundary = kOnEdge * std::min(pair.a.shape.boundingRadius, pair.b.shape.boundingRadius);
    clip::contactPoints<false>(pair.a, pair.b, axis, margin, boundary, buffers.scratch, pair.addTo(manifold));
    Real least = std::numeric_limits<Real>::infinity();
    for (int i = 0; i < manifold.count; ++i) least = std::min(least, manifold.points[i].separation);

    // Точка среза и её проекция на грань дают верхнюю границу расстояния, м. Если она ниже порога, с которого ребро
    // лучше грани, рёбра ничего не изменят.
    const Real floor = manifold.count ? least + kEdgeTolerance : std::min(axis.separation, kEdgeTolerance);
    const Real roundoff = sat::axisRoundoff(pair.a, pair.b);
    if (manifold.count && abs(least) + roundoff <= std::min(floor, margin)) return manifold;

    const SeparatingAxis edge = search.edges(axis, floor, margin);
    if (edge.kind == SeparatingAxis::Kind::EdgePair) {
        axis = edge;
        if (edge.separation > margin) return {};
        replaceByEdgeContact(pair, edge, manifold);
    } else if (!manifold.count && axis.separation < -roundoff) {
        // Пустой срез одной грани ещё не означает разрыва: ни одна ось тела не разделяет, и берётся опорная вершина.
        addDeepestVertex(pair, axis, manifold);
    }
    return manifold;
}

ContactManifold HullVsHullAlgorithm::collide(const ConvexShape& a, const Transform& poseA, const ConvexShape& b,
                                             const Transform& poseB, const ClosestPoints& closest, Real margin,
                                             Real boundary) const {
    const ConvexHull& hullA = *a.hull();
    const ConvexHull& hullB = *b.hull();
    ContactManifold manifold = clipPair<true>({hullA, poseA, hullB, poseB}, margin, boundary, distanceBound(closest));
    // Отсечение граней даёт точки, только когда грани перекрываются в плане. Если тела
    // касаются вершиной или ребром в стороне от грани, отсечение не оставляет ни одной точки,
    // хотя касание есть; тогда контакт — ближайшие точки, как у скруглённых форм.
    if (manifold.count > 0 || closest.coresOverlap) return manifold;
    // У призмы рельефа запасного контакта «ближайшими точками» нет: рядом со швом ближайшие
    // точки — ребро бруска и боковое ребро призмы, нормаль между ними почти горизонтальна,
    // и такой контакт останавливал бы брусок, подъезжающий к шву.
    if (hullA.outerFace >= 0 || hullB.outerFace >= 0) return manifold;
    if (closest.distance > margin) return manifold;
    manifold.normal = closest.normal;
    manifold.roundA = a.radius;
    manifold.roundB = b.radius;
    manifold.add({closest.onA, closest.onB, closest.distance, 0});
    return manifold;
}

} // namespace kp
