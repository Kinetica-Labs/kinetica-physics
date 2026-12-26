// Где полосы сочленения при нынешних позах тел. Расставляются заново каждый раз, когда кусок сверяется с позами.
//
// Полоса — прямая, вдоль которой действует сила. Откуда она берётся, зависит от сочленения:
//   placeOnLine   прямая неподвижна в теле a: ползун, шарнир, тяга, привязь
//   placeOnPath   касательная к кривой, по которой едет тело b
//   placeOnCone   поперёк главной оси, туда, куда она наклонилась: предел наклона
//   placeOnWeld   поперёк оси изгиба: упругая сварка

#include "LinePatch.hpp"

#include "math/FloatLanes.hpp"

#include <algorithm>

namespace kp {
namespace {

constexpr int kLanesPerPatch = 4;
constexpr Vector3 kX{1, 0, 0}, kY{0, 1, 0}, kZ{0, 0, 1}; // оси сочленения; x — главная

// Полоса при нынешних позах, оси мира, м. Прямая может быть касательной к кривой (ConePatch::bend).
struct LaneNow {
    Vector3 rail, armB, axis; // точка прямой от центра тела a, точка тела b от его центра
    Real change = 0;          // насколько координата сочленения ушла с начала кадра, м или рад
    Real bend = 0;
    Vector3 along;
    Vector3 turningArm; // м: ConePatch::turningArm
    Vector3 tiltAxisA, tiltAxisB;
    Real gap = 0;     // м до предела хода
    Real stretch = 0; // м: растяжение полосы упругой сварки
};

// Повороты тел с начала кадра и вектор от центра тела a к центру тела b.
struct PairNow {
    Quaternion turnA, turnB;
    Vector3 centers;
};

// Насколько координата сочленения изменилась с начала кадра: м или рад.
Real coordinateChange(const LineJoint& joint, const LineJoint::Lane& lane, const PairNow& now) {
    if (joint.isAngular) {
        const Vector3 y = now.turnB.rotate(joint.turnedY);
        const Real change = atan2(y.dot(now.turnA.rotate(joint.z)), y.dot(now.turnA.rotate(joint.y))) -
                            joint.startCoordinate;
        return change > kPi ? change - 2 * kPi : change < -kPi ? change + 2 * kPi : change;
    }
    const Vector3 offset = now.centers + now.turnB.rotate(lane.armB) - now.turnA.rotate(lane.armA);
    const Vector3 startOffset = joint.centers + lane.armB - lane.armA;
    const Real change = now.turnA.rotate(lane.axis).dot(offset) - lane.axis.dot(startOffset);
    return lane.isLimit ? joint.side * change : change; // прямая предела смотрит от него
}

// Ось наклона n = x_a × x_b, силы — вдоль x_a × n: момент пары равен −n.
LaneNow placeOnCone(const LineJoint& joint, const LineJoint::Lane& lane, const PairNow& now) {
    constexpr Real kParallelSine = Real(1e-7); // при меньшем направления наклона нет, годится любое
    LaneNow to;
    to.tiltAxisA = now.turnA.rotate(joint.coneAxisA);
    to.tiltAxisB = now.turnB.rotate(joint.coneAxisB);
    const Vector3 across = to.tiltAxisA.cross(to.tiltAxisB);
    const Real sine = across.length();
    const Vector3 n = sine > kParallelSine ? (1 / sine) * across : now.turnA.rotate(joint.z);
    to.turningArm = (lane.coneEnd * lane.lever) * to.tiltAxisA;
    to.axis = lane.coneEnd * to.tiltAxisA.cross(n);
    to.rail = now.turnA.rotate(lane.armA) + to.turningArm;
    to.armB = to.rail - now.centers;
    to.gap = lane.lever * (joint.coneHalfAngle - atan2(sine, to.tiltAxisA.dot(to.tiltAxisB)));
    return to;
}

// Оси пары сил повёрнуты на половину изгиба: при плоском изгибе момент тогда — ровно производная энергии по углу.
LaneNow placeOnWeld(const LineJoint& joint, const LineJoint::Lane& lane, const PairNow& now) {
    const Quaternion frameA = now.turnA * joint.weldFrameA;
    const Vector3 bend = rotationVector(frameA.conjugate() * (now.turnB * joint.weldFrameB));
    const Quaternion middle = frameA * Quaternion::fromRotationVector(Real(0.5) * bend);
    const Vector3 axes[3] = {middle.rotate(kX), middle.rotate(kY), middle.rotate(kZ)};
    const Real spread = abs(lane.lever);
    LaneNow to;
    to.turningArm = lane.lever * axes[(lane.bendAxis + 1) % 3];
    to.axis = (lane.lever / spread) * axes[(lane.bendAxis + 2) % 3];
    to.rail = now.turnA.rotate(lane.armA) + to.turningArm;
    to.armB = to.rail - now.centers;
    to.stretch = spread * bend[lane.bendAxis];
    return to;
}

// Прямая неподвижна в теле a и поворачивается вместе с ним.
LaneNow placeOnLine(const LineJoint& joint, const LineJoint::Lane& lane, const PairNow& now) {
    LaneNow to;
    to.rail = now.turnA.rotate(lane.armA);
    to.turningArm = now.turnA.rotate(lane.turningArm);
    to.armB = lane.isOnA ? to.rail - now.centers : now.turnB.rotate(lane.armB);
    to.axis = now.turnA.rotate(lane.axis);

    if (lane.rodLength > 0) { // стержень держит вдоль себя, как бы ни повернулся
        const Vector3 span = now.centers + to.armB - to.rail;
        if (const Real length = span.length(); length > kEpsilon * lane.rodLength) to.axis = (1 / length) * span;
    }

    if (lane.isSpring || lane.isLimit) to.change = coordinateChange(joint, lane, now);
    if (lane.isLimit) to.gap = joint.gapToLimit(lane, to.change);
    return to;
}

// Прямая каждой полосы — касательная к кривой, которую её точка описывает вместе с тройкой кривой. Сила поперёк такой
// касательной работы не совершает.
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
    if (lane.isLimit) to.gap = joint.gapToLimit(lane, to.change);
    to.bend = lane.isPlaced ? axis.dot(curvature) : 0;
    to.along = orientationA.rotate(along);
    return to;
}

LaneNow placeOf(const LineJoint& joint, const LineJoint::Lane& lane, const PairNow& now) {
    if (joint.path) return placeOnPath(joint, lane, now);
    if (lane.coneEnd != 0) return placeOnCone(joint, lane, now);
    if (lane.isElastic()) return placeOnWeld(joint, lane, now);
    return placeOnLine(joint, lane, now);
}

} // namespace

void placeLines(const LineJoint& joint, int first, SubstepPair states, ConePatch& patch) {
    const PairNow now{turnOf(states.a), turnOf(states.b),
                      joint.centers + toReal(states.b.deltaPosition - states.a.deltaPosition)};
    patch.isJoint = patch.isLine = true;
    patch.pointCount = std::min(kLanesPerPatch, joint.count - first);
    patch.fresh = patch.friction = patch.separation = Lanes{};
    patch.axes[1] = patch.axes[2] = Lanes3{};

    for (int k = 0; k < patch.pointCount; ++k) {
        const LineJoint::Lane& lane = joint.lanes[first + k];
        const LaneNow place = placeOf(joint, lane, now);

        setLane(patch.axes[0], k, place.axis);
        setLane(patch.rail, k, place.rail);
        setLane(patch.armA, k, now.centers + place.armB);
        setLane(patch.armB, k, place.armB);
        setLane(patch.along, k, place.along);
        setLane(patch.turningArm, k, place.turningArm);
        setLane(patch.tiltAxisA, k, place.tiltAxisA);
        setLane(patch.tiltAxisB, k, place.tiltAxisB);

        patch.bend[k] = place.bend;
        patch.stretch[k] = place.stretch;
        patch.lineGap[k] = place.gap;
        patch.rodLength[k] = lane.rodLength;
        patch.isPlaced[k] = lane.isPlaced;
        patch.drag[k] = lane.drag;
        patch.elasticity[k] = lane.elasticity;
        patch.viscosity[k] = lane.viscosity;

        const Real pull = lane.stiffness * (lane.startStretch + place.change);
        patch.lowest[k] = lane.isSpring ? -pull : lane.lowest;
        patch.highest[k] = lane.isSpring ? -pull : lane.highest;
    }
}

} // namespace kp
