#include "ContactNow.hpp"

#include "collision/InheritImpulses.hpp"
#include "collision/PartPlacement.hpp"
#include "collision/contact_patch/BoxPatch.hpp"
#include "collision/contact_patch/RoundVsHullPatch.hpp"
#include "collision/narrowphase/Gjk.hpp"

#include <algorithm>
#include <limits>

namespace kp {
namespace {

size_t partIndexOf(const PartPlacement& placement, int body, int part) {
    return size_t(placement.firstPart[size_t(body)] + part);
}

// Часть там, где тело стоит сейчас: центр масс в centre, поворот с начала кадра turn.
PlacedPart placeNow(const PlacedPart& atStart, const Body& body, int part, Vector3 centre, Quaternion turn) {
    const Transform start = body.partPose(part);
    const Transform pose{turn.rotate(start.position - body.position), turn * start.orientation};
    PlacedPart placed = atStart;
    placed.arm = pose.position;
    placed.centre = centre + pose.position;
    placed.setAxes(pose);
    return placed;
}

// Касание по форме частей; false — его нет или формул для такой пары нет.
bool collideNow(const ShapedPart& a, const ShapedPart& b, const Contact& previous, Contact& found) {
    Real separationBound = 0;
    if (a.placed.isBox() && b.placed.isBox()) {
        found.pinnedA = found.pinnedB = true;
        const Within anyDistance{std::numeric_limits<Real>::infinity(), nullptr, separationBound, true};
        return collideBoxes(a.placed, b.placed, anyDistance, &previous, found);
    }
    if (a.core.facet || b.core.facet) return false;
    SimplexCache simplex;
    const Within nearby{kSpeculativeDistance, nullptr, separationBound};
    return collideRound(a, b, nearby, &previous, simplex, found) == TouchResult::Touching;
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

bool isBetweenBoxes(const ContactList& list, const Contact& contact) {
    const PartPlacement& placement = *list.placement;
    return placement.parts[partIndexOf(placement, contact.a(), contact.key[2])].isBox() &&
           placement.parts[partIndexOf(placement, contact.b(), contact.key[3])].isBox();
}

Contact findContactNow(const ContactList& list, const Contact& contact, const std::vector<Body>& bodies,
                       const PairTravel& travel) {
    const PartPlacement& placement = *list.placement;
    const size_t partA = partIndexOf(placement, contact.a(), contact.key[2]);
    const size_t partB = partIndexOf(placement, contact.b(), contact.key[3]);
    const Body& a = bodies[size_t(contact.a())];
    const Body& b = bodies[size_t(contact.b())];
    const Vector3 between = b.position - a.position + travel.shift;
    const PlacedPart nowA = placeNow(placement.parts[partA], a, contact.key[2], {}, travel.turnA);
    const PlacedPart nowB = placeNow(placement.parts[partB], b, contact.key[3], between, travel.turnB);

    Contact found;
    found.key = contact.key;
    found.friction = contact.friction;
    found.restitution = contact.restitution;
    found.isDynamicA = contact.isDynamicA;
    found.isDynamicB = contact.isDynamicB;
    if (collideNow({nowA, placement.shapes[partA].core}, {nowB, placement.shapes[partB].core}, contact, found))
        inheritImpulses(found, contact, {travel.turnA, travel.turnB, between});
    else
        found.pointCount = 0;
    return found;
}

// Плечо в записи кадра. Точка, закреплённая на теле, повернулась с ним, и её плечо возвращается к началу кадра. По
// круглому телу точка катится и остаётся под его центром: возвращённое плечо ушло бы в сторону, и опора тормозила бы
// качение.
void returnToFrameStart(Contact& contact, const PairTravel& travel) {
    const Vector3 normal = toReal(contact.normal);
    for (int k = 0; k < contact.pointCount; ++k) {
        PointInput<float>& point = contact.points[size_t(k)];
        const Vector3 armA = contact.pinnedA ? travel.startArmA(toReal(point.armA)) : toReal(point.armA);
        const Vector3 armB = contact.pinnedB ? travel.startArmB(toReal(point.armB)) : toReal(point.armB);
        const Vector3 shift = travel.pointShift(travel.turnA.rotate(armA), travel.turnB.rotate(armB));
        point.separation -= float(normal.dot(shift));
        point.armA = toFloat(armA);
        point.armB = toFloat(armB);
    }
}

bool renewContact(ContactList& list, size_t index, const std::vector<Body>& bodies,
                  const StepArray<BodyState>& states) {
    Contact& contact = list.contacts[index];
    if (isMeeting(list.edges, index)) return false;
    if (list.bodyData[size_t(contact.a())].startsElsewhere || list.bodyData[size_t(contact.b())].startsElsewhere)
        return false;

    const PairTravel travel(states[size_t(contact.a())], states[size_t(contact.b())]);
    if (isBetweenBoxes(list, contact) && gapNow(contact, travel) > kSpeculativeDistance) return false;

    Contact found = findContactNow(list, contact, bodies, travel);
    if (!found.pointCount) return false;
    returnToFrameStart(found, travel);
    contact = found;
    return true;
}

} // namespace kp
