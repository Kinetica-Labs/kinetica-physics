#pragma once
// Контакт двух многогранников: отсечение грани одного по контуру грани другого.

#include "collision/narrowphase/NarrowPhaseAlgorithm.hpp"
#include "collision/shapes/ConvexHull.hpp"

namespace kp {

struct SeparatingAxis;
struct SeparatingAxisCache;

class HullVsHullAlgorithm final : public NarrowPhaseAlgorithm {
public:
    ContactManifold collide(const ConvexShape& a, const Transform& poseA, const ConvexShape& b, const Transform& poseB,
                            const ClosestPoints& closest, Real margin, Real boundary) const override;
    // Только отсечение граней, без запасного контакта ближайшими точками.
    static ContactManifold clipFaces(const ConvexHull& a, const Transform& poseA, const ConvexHull& b,
                                     const Transform& poseB, Real margin, Real boundary = kOnBoundary);

    // Площадка из одной обрезанной грани, в порядке обхода, для последовательных точечных строк.
    static ContactManifold incidentPatch(const ConvexShape& a, const Transform& poseA, const ConvexShape& b,
                                         const Transform& poseB, const ClosestPoints& closest, Real margin,
                                         Real boundary);
    // Нескруглённые оболочки без швов. Ось в осях A, зазор в м. При превышении
    // margin достаточно любой разделяющей оси. Ближайшие точки не нужны.
    static ContactManifold incidentPatch(const ConvexHull& a, const Transform& poseA, const ConvexHull& b,
                                         const Transform& poseB, Real margin, SeparatingAxis& axis,
                                         const SeparatingAxisCache& prior);

private:
    template<bool adjacent> static ContactManifold collideHulls(const ConvexShape& a, const Transform& poseA,
                                                                const ConvexShape& b, const Transform& poseB,
                                                                const ClosestPoints& closest, Real margin,
                                                                Real boundary);
    // distance — верхняя граница зазора любой оси: расстояние между телами, у вошедших друг в друга — ноль. По ней
    // отбрасываются оси пар рёбер, которые не могут победить; бесконечность — расстояние не известно.
    template<bool adjacent> static ContactManifold clip(const ConvexHull& a, const Transform& poseA,
                                                        const ConvexHull& b, const Transform& poseB, Real margin,
                                                        Real boundary, Real distance);
};

} // namespace kp
