#include <collision/narrowphase/HullVsHullAlgorithm.h>

#include "ClipBuffers.h"
#include "WideHullAxes.h"
#include "Sat.h"
#include "TransformedHull.h"
#include <math/StepMemory.h>

namespace kp {
namespace {

// Тела вошли друг в друга глубже запаса boundary (на столько ось грани предпочитается паре рёбер и
// обрезка терпит совпадающие рёбра), а обрезка по контуру опорной грани не оставила точек: контакт у
// края грани, где ось выбрана гранью. Без точки такая пара не расталкивалась вовсе и стояла в
// перекрытии (куча из 64 составных тел: до 16 мм). Точка — самая глубокая вершина вошедшего тела вдоль
// оси: её зазор — зазор оси, и тела расходятся по оси наименьшего проникновения. Как точки обрезки
// (HullClip.h, contactPoints): у грани A точка лежит на B, у грани B — на A. У призмы рельефа
// (outerFace) контакт идёт только через наружную грань, и запасной точки нет.
void addDeepestVertex(const TransformedView& A, const TransformedView& B, const SeparatingAxis& axis,
                      const Transform& poseA, ContactManifold& manifold) {
    const bool onB = axis.kind == SeparatingAxis::Kind::FaceB;
    const TransformedView& incident = onB ? A : B;
    const Vector3 into = onB ? axis.normal : -1 * axis.normal; // внутрь опорного тела
    int deepest = 0;
    Real most = incident.vertices[0].dot(into);
    for (int i = 1; i < incident.shape.vertexCount; ++i)
        if (const Real along = incident.vertices[i].dot(into); along > most) {
            most = along;
            deepest = i;
        }
    const Vector3 vertex = incident.vertices[deepest];
    const std::uint32_t id = clip::vertexId(deepest);
    if (onB) {
        const Vector3 n = B.normals[axis.featureB];
        const Real separation = n.dot(vertex - B.pointOnFace(axis.featureB));
        manifold.add(
            {poseA.point(vertex), poseA.point(vertex + separation * axis.normal), separation, 0x40000000u | id});
    } else {
        const Real separation = axis.normal.dot(vertex - A.pointOnFace(axis.featureA));
        manifold.add({poseA.point(vertex - separation * axis.normal), poseA.point(vertex), separation, id});
    }
}

// При равенстве зазоров в пределах округления — грань A: иначе у
// зеркальных пар частей оси разные, и ровный удар закручивает тело.
SeparatingAxis referenceFace(const TransformedView& a, const TransformedView& b, Real margin) {
    const Real tie = sat::axisRoundoff(a, b);
    const auto fa = sat::faceAxis(a, b, tie);
    if (fa.gap > margin) return {SeparatingAxis::Kind::FaceA, fa.gap, a.normals[fa.face], fa.face, 0};
    const auto fb = sat::faceAxis(b, a, tie);
    if (fa.gap >= fb.gap - tie) return {SeparatingAxis::Kind::FaceA, fa.gap, a.normals[fa.face], fa.face, 0};
    return {SeparatingAxis::Kind::FaceB, fb.gap, -b.normals[fb.face], 0, fb.face};
}

void finiteEdgeContact(const TransformedView& a, const TransformedView& b, const Transform& pose,
                       const SeparatingAxis& edge, ContactManifold& manifold) {
    const auto ea = a.shape.edges[edge.featureA];
    const auto eb = b.shape.edges[edge.featureB];
    const Vector3 p = a.vertices[ea.tail];
    const Vector3 q = b.vertices[eb.tail];
    Vector3 onA, onB;
    if (!clip::closestWithinEdges(p, a.vertices[ea.head] - p, q, b.vertices[eb.head] - q, onA, onB)) return;
    manifold.points.clear();
    manifold.normal = pose.direction(edge.normal);
    manifold.onFace = manifold.faceOnB = false;
    const auto id = 0xc0000000u | (std::uint32_t(edge.featureA) << 12) | std::uint32_t(edge.featureB);
    manifold.add({pose.point(onA), pose.point(onB), edge.normal.dot(onB - onA), id});
}

struct AxisSearch {
    const TransformedHull& a;
    const TransformedHull& b;
    const SeparatingAxisCache* prior;
#ifdef KP_WIDE_AXES
    bool wide = prior && __builtin_cpu_supports("avx2") && wideaxes::supported(a.view.shape, b.view.shape);
#endif
    SeparatingAxis faces(Real margin) const {
#ifdef KP_WIDE_AXES
        if (wide) return wideaxes::faces(a.view, b.view, margin, *prior);
#endif
        return referenceFace(a.view, b.view, margin);
    }
    SeparatingAxis edges(SeparatingAxis face, Real floor, Real margin) const {
#ifdef KP_WIDE_AXES
        if (wide) return wideaxes::edges(a.view, b.view, face, floor, margin, *prior);
#endif
        return findEdgeAbove(a, b, face, floor, margin, prior);
    }
};

ContactManifold finitePatch(const TransformedHull& a, const TransformedHull& b, const Transform& pose, Real margin,
                            Real distance, SeparatingAxis& axis, const SeparatingAxisCache* prior = nullptr) {
    const AxisSearch search{a, b, prior};
    const auto face = search.faces(margin);
    axis = face;
    ContactManifold manifold;
    if (face.separation > margin) return manifold;
    manifold.normal = pose.direction(face.normal);
    manifold.onFace = true;
    manifold.faceOnB = face.kind == SeparatingAxis::Kind::FaceB;
    const ClipBuffers buffers(clipCapacity(a.view.shape, b.view.shape));
    Real least = std::numeric_limits<Real>::infinity();
    constexpr Real kOnEdge = Real(1e-6); // доля радиуса меньшего тела: вершина ближе к краю чужой грани — на нём
    clip::contactPoints<false>(a.view, b.view, face, margin, 0,
                               kOnEdge * std::min(a.view.shape.boundingRadius, b.view.shape.boundingRadius),
                               buffers.scratch, [&](Vector3 p, Vector3 q, Real gap, std::uint32_t id) {
                                   manifold.add({pose.point(p), pose.point(q), gap, id});
                                   least = std::min(least, gap);
                               });
    constexpr Real edgeTolerance = Real(0.005); // м, B3_LINEAR_SLOP
    const Real floor = manifold.count ? least + edgeTolerance : std::min(face.separation, edgeTolerance);
    // Точка среза и её проекция на грань дают верхнюю границу расстояния, м.
    // Если она ниже порога выбора ребра и полосы, рёбра ничего не изменят.
    const Real upper = std::min(distance, abs(least));
    if (manifold.count && upper + sat::axisRoundoff(a.view, b.view) <= std::min(floor, margin)) return manifold;
    // Выбор грани или пары конечных рёбер как в Box3D convex_manifold.c:1528–1596.
    const auto edge = search.edges(face, floor, margin);
    if (edge.kind == SeparatingAxis::Kind::EdgePair) {
        axis = edge;
        if (edge.separation > margin) return {};
        finiteEdgeContact(a.view, b.view, pose, edge, manifold);
    }
    // Пустой срез одной треугольной грани ещё не означает разрыва.
    // Лишь после проверки всех осей и только при пересечении берём опорную вершину.
    if (!manifold.count && axis.kind != SeparatingAxis::Kind::EdgePair &&
        axis.separation < -sat::axisRoundoff(a.view, b.view))
        addDeepestVertex(a.view, b.view, axis, pose, manifold);
    return manifold;
}

} // namespace

ContactManifold HullVsHullAlgorithm::clipFaces(const ConvexHull& a, const Transform& poseA, const ConvexHull& b,
                                               const Transform& poseB, Real margin, Real touching, Real boundary) {
    return clip<true>(a, poseA, b, poseB, margin, touching, boundary, false, std::numeric_limits<Real>::infinity());
}

template<bool adjacent> ContactManifold HullVsHullAlgorithm::clip(const ConvexHull& a, const Transform& poseA,
                                                                  const ConvexHull& b, const Transform& poseB,
                                                                  Real margin, Real touching, Real boundary,
                                                                  bool pushOut, Real distance) {
    // Рабочие массивы поиска (таблицы осей, точки отсечения) отдаются сразу после
    // пары: следующая пара берёт ту же, ещё горячую память, а не сдвигает запас
    // шага дальше. Ответ — ContactManifold — в запасе не лежит.
    const StepMemory::Scope scope;
    ContactManifold manifold;
    // Как и разделяющая ось, работа идёт в осях тела A; в мир переводится ответ.
    const TransformedHull A(a);
    const TransformedHull B(b, poseA.relative(poseB));
    SeparatingAxis axis, faces;
    if (!findContactAxis(A, B, margin, boundary, axis, &faces, distance)) return manifold;
    const ClipBuffers buffers(clipCapacity(A.view.shape, B.view.shape));
    const ClipScratch& scratch = buffers.scratch;
    if (!clip::settleAxis(axis, A.view, B.view, margin, touching, boundary, scratch, &faces)) return manifold;
    manifold.normal = poseA.direction(axis.normal);
    manifold.onFace = axis.kind != SeparatingAxis::Kind::EdgePair;
    manifold.faceOnB = axis.kind == SeparatingAxis::Kind::FaceB;
    clip::contactPoints<adjacent>(A.view, B.view, axis, margin, touching, boundary, scratch,
                                  [&](Vector3 onA, Vector3 onB, Real separation, std::uint32_t id) {
                                      manifold.add({poseA.point(onA), poseA.point(onB), separation, id});
                                  });
    if (pushOut && manifold.count == 0 && axis.separation < -boundary && axis.kind != SeparatingAxis::Kind::EdgePair &&
        a.outerFace < 0 && b.outerFace < 0)
        addDeepestVertex(A.view, B.view, axis, poseA, manifold);
    return manifold;
}

ContactManifold HullVsHullAlgorithm::collide(const ConvexShape& a, const Transform& poseA, const ConvexShape& b,
                                             const Transform& poseB, const ClosestPoints& closest, Real margin,
                                             Real touching, Real boundary) const {
    return collideHulls<true>(a, poseA, b, poseB, closest, margin, touching, boundary);
}

ContactManifold HullVsHullAlgorithm::incidentPatch(const ConvexShape& a, const Transform& poseA, const ConvexShape& b,
                                                   const Transform& poseB, const ClosestPoints& closest, Real margin,
                                                   Real touching, Real boundary) {
    const auto& hullA = *a.hull();
    const auto& hullB = *b.hull();
    if (hullA.outerFace >= 0 || hullB.outerFace >= 0)
        return collideHulls<false>(a, poseA, b, poseB, closest, margin, touching, boundary);
    const StepMemory::Scope scope;
    const TransformedHull A(hullA);
    const TransformedHull B(hullB, poseA.relative(poseB));
    SeparatingAxis axis;
    return finitePatch(A, B, poseA, margin, closest.coresOverlap ? Real(0) : closest.distance, axis);
}

ContactManifold HullVsHullAlgorithm::incidentPatch(const ConvexHull& a, const Transform& poseA, const ConvexHull& b,
                                                   const Transform& poseB, Real margin, SeparatingAxis& axis,
                                                   const SeparatingAxisCache& prior) {
    const StepMemory::Scope scope;
    const TransformedHull A(a);
    const TransformedHull B(b, poseA.relative(poseB));
    return finitePatch(A, B, poseA, margin, std::numeric_limits<Real>::infinity(), axis, &prior);
}

template<bool adjacent> ContactManifold HullVsHullAlgorithm::collideHulls(const ConvexShape& a, const Transform& poseA,
                                                                          const ConvexShape& b, const Transform& poseB,
                                                                          const ClosestPoints& closest, Real margin,
                                                                          Real touching, Real boundary) {
    const ConvexHull& hullA = *a.hull();
    const ConvexHull& hullB = *b.hull();
    ContactManifold manifold = clip<adjacent>(hullA, poseA, hullB, poseB, margin, touching, boundary, true,
                                              closest.coresOverlap ? Real(0) : closest.distance);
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
