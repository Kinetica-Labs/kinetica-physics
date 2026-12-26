#include "ContactSnapshot.hpp"

#include "ConeMath.hpp"
#include "FrictionSpread.hpp"
#include "math/FloatLanes.hpp"
#include "math/Tolerances.hpp"

namespace kp {
namespace {

constexpr Real kFullWeightGap = Real(0.02); // м: у точки с меньшим зазором вес единица, на удвоенном — ноль
constexpr Real kLeverShare = Real(1e-6);    // доля разброса всех точек, ниже которой у нагруженных нет плеча

// Координата каждой точки вдоль оси.
Lanes coordinateAlong(Vector3 axis, const Lanes3& points) {
    return axis.x * points.x + axis.y * points.y + axis.z * points.z;
}

// Трение касания с прошлого кадра — его точкам, не выше предела каждой (spreadFriction). У одной нагруженной
// точки плеча нет, и момент ей не передать.
void warmStartFriction(const Contact& contact, ContactSnapshot& snapshot) {
    const Real totalNormal = sum(snapshot.impulse.x);
    if (!(totalNormal > 0)) return;

    const Vector3 tangent = toReal(contact.impulse.tangent);
    const FrictionImpulse target{tangent.dot(snapshot.axes[1]), tangent.dot(snapshot.axes[2]), contact.impulse.twist};
    const Lanes share = snapshot.impulse.x * (1 / totalNormal);
    const Real centerY = sum(share * snapshot.y);
    const Real centerZ = sum(share * snapshot.z);
    const Lanes fromCenterY = snapshot.y - centerY;
    const Lanes fromCenterZ = snapshot.z - centerZ;
    const Lanes reachSquared = fromCenterY * fromCenterY + fromCenterZ * fromCenterZ;

    // Момент касания считан вокруг его центра, а точки раскладывают его вокруг центра нормальных импульсов:
    // переносим на разность d центров, M' = M − d × F.
    const Real twist = target.twist -
                       ((centerY - snapshot.middleY) * target.z - (centerZ - snapshot.middleZ) * target.y);
    const bool hasLeverArms = sum(share * reachSquared) > kLeverShare * sum(snapshot.live * reachSquared);
    const FrictionReply reply = spreadFriction(
        {share, fromCenterY, fromCenterZ, contact.friction * totalNormal, hasLeverArms}, {target.y, target.z, twist});
    snapshot.impulse.y = reply.y;
    snapshot.impulse.z = reply.z;
}

} // namespace

ContactSnapshot snapshotOf(const Contact& contact) {
    ContactSnapshot snapshot;

    // Оси заново в Real: перекос осей float (1e-7), умноженный на жёсткость 1/ε, вырастал до тысячных долей
    // веса, и импульс терялся.
    const Vector3 given = toReal(contact.normal);
    const Vector3 normal = (1 / given.length()) * given;
    const Vector3 firstTangent = tangentOf(normal);
    snapshot.axes[0] = normal;
    snapshot.axes[1] = firstTangent.cross(normal);
    snapshot.axes[2] = firstTangent;

    for (int k = 0; k < contact.pointCount; ++k) {
        const PointInput<float>& point = contact.points[k];
        setLane(snapshot.armA, k, point.armA);
        setLane(snapshot.armB, k, point.armB);
        snapshot.separation[k] = point.separation;
        snapshot.live[k] = 1;
        snapshot.impulse.x[k] = contact.impulse.normal[k];
    }

    // Центр касания — по весам точек, как у проходов (prepareMasses).
    const Lanes weight = snapshot.live *
                         kp::smaller(all(1), kp::larger(all(kLeastWeight), 2 - snapshot.separation / kFullWeightGap));
    snapshot.y = coordinateAlong(snapshot.axes[1], snapshot.armA);
    snapshot.z = coordinateAlong(snapshot.axes[2], snapshot.armA);
    snapshot.middleY = sum(weight * snapshot.y) / sum(weight);
    snapshot.middleZ = sum(weight * snapshot.z) / sum(weight);

    warmStartFriction(contact, snapshot);
    return snapshot;
}

} // namespace kp
