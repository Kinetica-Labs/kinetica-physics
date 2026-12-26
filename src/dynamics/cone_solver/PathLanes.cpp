// Сочленение по кривой (PathJoint) в точном решателе: полосы те же, что у ползуна, а прямая каждой идёт по касательной
// к кривой, которую её точка описывает вместе с тройкой кривой. Сила поперёк такой касательной работы не совершает.

#include "LinePatch.hpp"

namespace kp {

LaneNow placeOnPath(const LineJoint& joint, const LineJoint::Lane& lane, const PairNow& now) {
    const PathJoint& path = *joint.path;
    const Quaternion orientationA = now.turnA * joint.orientationA;
    const Quaternion orientationB = now.turnB * joint.orientationB;
    const Vector3 rider = orientationA.rotateInverse(now.centers + orientationB.rotate(path.anchorB));
    const PathJoint::Place place = path.placeOf(rider);
    const Quaternion frame = path.frameAt(place.u);
    const Vector3 offset = frame.rotate(lane.offset);

    // Путь точки полосы: её касательная на метр кривой и кривизна.
    Vector3 passed = path.path().tangent(place.u);
    Vector3 curvature = path.path().curvature(place.u);
    Vector3 offsetOnB = path.frameB.rotate(path.frameA.rotateInverse(offset));
    if (path.rotation == PathRotation::FollowPath) {
        const Vector3 turning = path.path().turning(place.u);
        passed += turning.cross(offset);
        curvature += path.path().turningChange(place.u).cross(offset) + turning.cross(turning.cross(offset));
        offsetOnB = path.rider().rotate(lane.offset);
    }
    const Vector3 along = (1 / passed.lengthSquare()) * passed;
    Vector3 axis = frame.rotate(lane.direction);
    if (lane.isPlaced) {
        axis -= axis.dot(passed) * along;
        axis = (1 / axis.length()) * axis;
    }

    LaneNow to;
    to.rail = orientationA.rotate(path.path().point(place.u) + offset);
    to.armB = orientationB.rotate(path.anchorB + offsetOnB);
    to.axis = orientationA.rotate(axis);
    to.change = place.along - joint.startCoordinate;
    if (lane.isLimit) to.gap = lane.lever * (joint.gap + joint.side * to.change);
    to.bend = lane.isPlaced ? axis.dot(curvature) : 0;
    to.along = orientationA.rotate(along);
    return to;
}

} // namespace kp
