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

    // Площадки основного шага — одна обрезанная грань целиком, в порядке обхода.
    //
    // Призма рельефа (outerFace) у одного из тел или у обоих: контакт только через её наружную грань.
    static ContactManifold prismPatch(const ConvexHull& a, const Transform& poseA, const ConvexHull& b,
                                      const Transform& poseB, const ClosestPoints& closest, Real margin, Real boundary);
    // Нескруглённые оболочки без швов. Ось в осях A, зазор в м. При превышении
    // margin достаточно любой разделяющей оси. Ближайшие точки не нужны.
    static ContactManifold incidentPatch(const ConvexHull& a, const Transform& poseA, const ConvexHull& b,
                                         const Transform& poseB, Real margin, SeparatingAxis& axis,
                                         const SeparatingAxisCache& prior);
};

} // namespace kp
