#include "JointPatch.hpp"

#include "body/PoseIntegration.hpp"
#include "math/FloatLanes.hpp"

#include <algorithm>
#include <limits>

namespace kp {
namespace {

// Точки сочленения в его осях, в долях d.
constexpr Real kHingePoints[2][3] = {{1, 0, 0}, {-1, 0, 0}};
constexpr Real kWeldPoints[4][3] = {{1, 1, 1}, {1, -1, -1}, {-1, 1, -1}, {-1, -1, 1}};

int pointCountOf(TurnLock turns) { return turns == TurnLock::none ? 1 : turns == TurnLock::acrossAxis ? 2 : 4; }

Vector3 pointOf(TurnLock turns, int k) {
    if (turns == TurnLock::none) return {};
    const Real(&p)[3] = turns == TurnLock::acrossAxis ? kHingePoints[k] : kWeldPoints[k];
    return {p[0], p[1], p[2]};
}

void setLane(Lanes3& to, int lane, Vector3 from) {
    to.x[lane] = from.x;
    to.y[lane] = from.y;
    to.z[lane] = from.z;
}

Vector3 laneOf(const Lanes3& from, int lane) { return {from.x[lane], from.y[lane], from.z[lane]}; }

} // namespace

Real jointSpread(const Body& a, const Body& b) {
    Real least = std::numeric_limits<Real>::infinity();
    for (const Body* body : {&a, &b}) {
        const Vector3 inverse = body->mass.inverseInertia;
        const Real largest = std::max({inverse.x, inverse.y, inverse.z});
        if (body->mass.inverseMass > 0 && largest > 0) least = std::min(least, sqrt(body->mass.inverseMass / largest));
    }
    return least;
}

JointStart placeJoint(const Joint& source, const PointLockRow& row, const std::vector<Body>& bodies, ConePatch& patch) {
    const Body& a = bodies[size_t(row.a)];
    const Body& b = bodies[size_t(row.b)];
    const Quaternion frameA = a.orientation * source.frameA;
    const Quaternion frameB = b.orientation * source.frameB;
    const Vector3 anchorA = a.orientation.rotate(source.anchorA);
    const Vector3 anchorB = b.orientation.rotate(source.anchorB);
    const Vector3 centers = b.position - a.position;

    patch.isJoint = true;
    patch.pointCount = pointCountOf(row.turns);
    patch.fresh = Lanes{};
    patch.axes[0].x = patch.axes[1].y = patch.axes[2].z = all(1); // оси мира

    const Real spread = row.turns == TurnLock::none ? 0 : jointSpread(a, b);
    // Доли λ = share · L × r складываются в момент L: Σ r × (L × r) = 2 d² L у двух точек на оси (L поперёк неё) и
    // 8 d² L у четырёх вершин.
    const Real turnShare = row.turns == TurnLock::none ? 0
                                                       : 1 / ((patch.pointCount == 2 ? 2 : 8) * spread * spread);
    const Vector3 linear = toReal(row.linearImpulse);
    const Vector3 angular = toReal(turnImpulse(row));
    JointStart start;
    for (int k = 0; k < patch.pointCount; ++k) {
        const Vector3 local = spread * pointOf(row.turns, k);
        const Vector3 offset = frameA.rotate(local);
        const Vector3 armA = anchorA + offset;
        const Vector3 armB = anchorB + frameB.rotate(local);
        setLane(start.armA, k, armA);
        setLane(start.armB, k, armB);
        setLane(start.gap, k, centers + armB - armA);
        setLane(patch.impulse, k, (1 / Real(patch.pointCount)) * linear + turnShare * angular.cross(offset));
    }
    patch.armA = start.armA;
    patch.armB = start.armB;
    patch.jointGap = start.gap;
    return start;
}

void storeJointImpulse(const ConePatch& patch, const BodyState& a, const BodyState& b, PointLockRow& row) {
    Vector3 linear, middle, angular;
    for (int k = 0; k < patch.pointCount; ++k) {
        linear += laneOf(patch.impulse, k);
        middle += (1 / Real(patch.pointCount)) * laneOf(patch.armA, k);
    }
    for (int k = 0; k < patch.pointCount; ++k)
        angular += (laneOf(patch.armA, k) - middle).cross(laneOf(patch.impulse, k));

    row.linearImpulse = toFloat(linear);
    row.angularImpulse = toFloat(angular);
    if (row.turns != TurnLock::acrossAxis) return;
    // У шарнира хранятся доли вдоль осей perpY и perpZ: они перпендикулярны.
    const FloatRotation frameA = product(a.deltaRotation, row.frameA);
    setHingeAxes(frameA, relativeTurn(frameA, product(b.deltaRotation, row.frameB)), row);
    const auto along = [&](Float3 axis) { return toFloat(angular).dot(axis) / axis.dot(axis); };
    row.angularImpulse = {along(row.perpY), along(row.perpZ), 0};
}

} // namespace kp
