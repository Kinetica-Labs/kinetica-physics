#include <dynamics/time_stepping/TrackedShapes.h>

#include <collision/shapes/Sphere.h>

namespace kp {

void TrackedShapes::track(const Body& partA, const Body& partB) {
    if (dynamic_cast<const Sphere*>(partA.shape.get()) && dynamic_cast<const Sphere*>(partB.shape.get())) return;
    m_shapeA = partA.shape.get(), m_shapeB = partB.shape.get();
    m_fromA = {partA.pose().position - partA.position, partA.pose().orientation};
    m_fromB = {partB.pose().position - partB.position, partB.pose().orientation};
}

ClosestPoints TrackedShapes::closest(const BodyMotion& a, const BodyMotion& b, Vector3 apart) const {
    const Transform poseA{a.moved + a.turned.rotate(m_fromA.position), (a.turned * m_fromA.orientation).unit()};
    const Transform poseB{apart + b.moved + b.turned.rotate(m_fromB.position), (b.turned * m_fromB.orientation).unit()};
    return closestPoints(*m_shapeA, poseA, *m_shapeB, poseB);
}

} // namespace kp
