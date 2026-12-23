#include <collision/narrowphase/Gjk.h>

namespace kp {

// Формы — простыми данными (ConvexShape::data): тот же closestPointsOf считает и видеокарта.
ClosestPoints closestPoints(const ConvexShape& a, const Transform& poseA, const ConvexShape& b, const Transform& poseB, Real farther, SimplexCache* cache) {
    return closestPointsOf(a.data(), a.coreVertices(), poseA, b.data(), b.coreVertices(), poseB, farther, cache);
}

} // namespace kp
