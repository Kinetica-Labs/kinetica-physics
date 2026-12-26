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
                            const ClosestPoints& closest, Real margin, Real touching, Real boundary) const override;
    // Только отсечение граней, без запасного контакта ближайшими точками.
    static ContactManifold clipFaces(const ConvexHull& a, const Transform& poseA, const ConvexHull& b,
                                     const Transform& poseB, Real margin, Real touching = 0,
                                     Real boundary = kOnBoundary);

    // Площадка из одной обрезанной грани, в порядке обхода, для последовательных точечных строк.
    static ContactManifold incidentPatch(const ConvexShape& a, const Transform& poseA, const ConvexShape& b,
                                         const Transform& poseB, const ClosestPoints& closest, Real margin,
                                         Real touching, Real boundary);
    // Нескруглённые оболочки без швов. Ось в осях A, зазор в м. При превышении
    // margin достаточно любой разделяющей оси. Ближайшие точки не нужны.
    static ContactManifold incidentPatch(const ConvexHull& a, const Transform& poseA, const ConvexHull& b,
                                         const Transform& poseB, Real margin, SeparatingAxis& axis,
                                         const SeparatingAxisCache& prior);

private:
    template<bool adjacent> static ContactManifold collideHulls(const ConvexShape& a, const Transform& poseA,
                                                                const ConvexShape& b, const Transform& poseB,
                                                                const ClosestPoints& closest, Real margin,
                                                                Real touching, Real boundary);
    // clipFaces; pushOut — если тела вошли друг в друга глубже boundary, а обрезка не
    // оставила точек, точка — самая глубокая вершина по оси; distance — верхняя граница
    // зазора любой оси: расстояние между телами, у вошедших друг в друга — ноль
    // (бесконечность — не известна): оси пар рёбер, которые не могут победить, не ищутся.
    template<bool adjacent> static ContactManifold clip(const ConvexHull& a, const Transform& poseA,
                                                        const ConvexHull& b, const Transform& poseB, Real margin,
                                                        Real touching, Real boundary, bool pushOut, Real distance);
};

} // namespace kp
