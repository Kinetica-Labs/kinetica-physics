#include "ContactNow.h"

#include "collision/InheritImpulses.h"
#include "collision/narrowphase/patch/BoxPatch.h"

#include <collision/shapes/ConvexHull.h>

#include <limits>

namespace kp {
namespace {

Quaternion turnOf(const BodyState& state) {
    const auto& turn = state.deltaRotation;
    return {turn.scalarPart, turn.vectorPart.x, turn.vectorPart.y, turn.vectorPart.z};
}

// Полуразмеры части, если она брусок, иначе nullptr.
const Vector3* boxHalfOf(const Body& body, int part) {
    const auto& shape = body.parts ? (*body.parts)[size_t(part)].shape : body.shape;
    const ConvexHull* hull = shape ? shape->hull() : nullptr;
    return hull ? hull->boxHalf() : nullptr;
}

// Брусок там, где тело стоит сейчас: центр масс в centre, поворот с начала кадра turn.
PlacedPart placeBox(const Body& body, int part, Vector3 centre, Quaternion turn) {
    const Transform start = body.partPose(part);
    const Transform pose{turn.rotate(start.position - body.position), turn * start.orientation};
    PlacedPart placed;
    placed.arm = pose.position;
    placed.centre = centre + pose.position;
    placed.axes[0] = pose.direction({1, 0, 0});
    placed.axes[1] = pose.direction({0, 1, 0});
    placed.axes[2] = pose.direction({0, 0, 1});
    placed.halfExtents = *boxHalfOf(body, part);
    placed.boundingRadius = placed.halfExtents.length();
    return placed;
}

} // namespace

PairTravel::PairTravel(const BodyState& a, const BodyState& b)
    : turnA(turnOf(a)), turnB(turnOf(b)), shift(toReal(b.deltaPosition - a.deltaPosition)) {}

bool isBetweenBoxes(const Contact& contact, const std::vector<Body>& bodies) {
    return boxHalfOf(bodies[size_t(contact.a())], contact.key[2]) &&
           boxHalfOf(bodies[size_t(contact.b())], contact.key[3]);
}

Contact findContactNow(const Contact& contact, const std::vector<Body>& bodies, const PairTravel& travel) {
    const Body& a = bodies[size_t(contact.a())];
    const Body& b = bodies[size_t(contact.b())];
    const Vector3 between = b.position - a.position + travel.shift;

    Contact found;
    found.key = contact.key;
    found.friction = contact.friction;
    found.restitution = contact.restitution;
    found.isDynamicA = contact.isDynamicA;
    found.isDynamicB = contact.isDynamicB;
    found.pinnedA = found.pinnedB = true;
    Real separationBound = 0;
    const Within anyDistance{std::numeric_limits<Real>::infinity(), nullptr, separationBound, true};
    if (collideBoxes(placeBox(a, contact.key[2], {}, travel.turnA), placeBox(b, contact.key[3], between, travel.turnB),
                     anyDistance, &contact, found))
        inheritImpulses(found, contact, {travel.turnA, travel.turnB, between});
    return found;
}

void returnToFrameStart(Contact& contact, const PairTravel& travel) {
    const Vector3 normal = toReal(contact.normal);
    for (int k = 0; k < contact.pointCount; ++k) {
        PointInput<float>& point = contact.points[size_t(k)];
        const Vector3 armA = toReal(point.armA);
        const Vector3 armB = toReal(point.armB);
        point.separation -= float(normal.dot(travel.pointShift(armA, armB)));
        point.armA = toFloat(travel.startArmA(armA));
        point.armB = toFloat(travel.startArmB(armB));
    }
}

} // namespace kp
