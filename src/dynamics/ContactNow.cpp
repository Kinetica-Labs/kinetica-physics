#include "ContactNow.hpp"

#include "collision/InheritImpulses.hpp"
#include "collision/contact_patch/BoxPatch.hpp"
#include "collision/shapes/ConvexHull.hpp"

#include <algorithm>
#include <limits>

namespace kp {
namespace {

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
    placed.setAxes(pose);
    placed.halfExtents = *boxHalfOf(body, part);
    placed.boundingRadius = placed.halfExtents.length();
    return placed;
}

// Наименьший зазор точек касания сейчас, м, вдоль его нормали.
Real gapNow(const Contact& contact, const PairTravel& travel) {
    const Vector3 normal = toReal(contact.normal);
    Real gap = std::numeric_limits<Real>::infinity();
    for (size_t k = 0; k < contact.pointCount; ++k) {
        const PointInput<float>& point = contact.points[k];
        const Vector3 shift = travel.pointShift(travel.turnA.rotate(toReal(point.armA)),
                                                travel.turnB.rotate(toReal(point.armB)));
        gap = std::min(gap, point.separation + normal.dot(shift));
    }
    return gap;
}

// Лежит ли прямо перед касанием другое касание той же пары. Его запись может менять другой поток, поэтому сверяются
// рёбра.
bool isMeeting(const EdgeArray& edges, size_t index) {
    if (index == 0) return false;
    const ContactEdge& previous = edges[index - 1];
    const ContactEdge& edge = edges[index];
    return previous.a == edge.a && previous.b == edge.b && previous.keyHash == edge.keyHash;
}

} // namespace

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

bool renewContact(ContactList& list, size_t index, const std::vector<Body>& bodies,
                  const StepArray<BodyState>& states) {
    Contact& contact = list.contacts[index];
    if (!isBetweenBoxes(contact, bodies) || isMeeting(list.edges, index)) return false;
    if (list.bodyData[size_t(contact.a())].startsElsewhere || list.bodyData[size_t(contact.b())].startsElsewhere)
        return false;

    const PairTravel travel(states[size_t(contact.a())], states[size_t(contact.b())]);
    if (gapNow(contact, travel) > kSpeculativeDistance) return false;

    Contact found = findContactNow(contact, bodies, travel);
    if (!found.pointCount) return false;
    returnToFrameStart(found, travel);
    contact = found;
    return true;
}

} // namespace kp
