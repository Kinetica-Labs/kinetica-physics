#include <collision/narrowphase/HullVsHullAlgorithm.h>

#include <collision/narrowphase/HullClip.h>
#include <collision/narrowphase/Sat.h>
#include <collision/narrowphase/TransformedHull.h>
#include <math/StepMemory.h>

namespace kp {

ContactManifold HullVsHullAlgorithm::clipFaces(const ConvexHull& a, const Transform& poseA, const ConvexHull& b, const Transform& poseB, Real margin, Real touching, Real boundary) {
    // Рабочие массивы поиска (таблицы осей, точки отсечения) отдаются сразу после пары: следующая пара берёт ту же, ещё горячую
    // память, а не сдвигает запас шага дальше. Ответ — ContactManifold — в запасе не лежит.
    const StepMemory::Scope scope;
    ContactManifold manifold;
    // Как и разделяющая ось, работа идёт в осях тела A; в мир переводится ответ.
    const TransformedHull A(a), B(b, poseA.relative(poseB));
    SeparatingAxis axis, faces;
    if (!findContactAxis(A, B, margin, boundary, axis, &faces)) return manifold;
    const int capacity = clipCapacity(A.view.shape, B.view.shape);
    const size_t points = size_t(capacity);
    StepArray<ContactCandidate> first(points), second(points);
    StepArray<int> firstOf(points), secondOf(points);
    const ClipScratch scratch{{first.data(), second.data()}, {firstOf.data(), secondOf.data()}, capacity};
    if (!clip::settleAxis(axis, A.view, B.view, margin, touching, boundary, scratch, &faces)) return manifold;
    manifold.normal = poseA.direction(axis.normal);
    manifold.faceOnB = axis.kind == SeparatingAxis::Kind::FaceB;
    clip::contactPoints(A.view, B.view, axis, margin, touching, boundary, scratch, [&](Vector3 onA, Vector3 onB, Real separation, std::uint32_t id) {
        manifold.add({poseA.point(onA), poseA.point(onB), separation, id});
    });
    return manifold;
}

ContactManifold HullVsHullAlgorithm::collide(const ConvexShape& a, const Transform& poseA, const ConvexShape& b, const Transform& poseB, const ClosestPoints& closest, Real margin,
                                             Real touching, Real boundary) const {
    const ConvexHull &hullA = *a.hull(), &hullB = *b.hull();
    ContactManifold manifold = clipFaces(hullA, poseA, hullB, poseB, margin, touching, boundary);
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
    manifold.roundA = a.radius, manifold.roundB = b.radius;
    manifold.add({closest.onA, closest.onB, closest.distance, 0});
    return manifold;
}

} // namespace kp
