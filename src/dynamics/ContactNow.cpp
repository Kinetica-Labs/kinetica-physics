#include "ContactNow.hpp"

#include "collision/ContactFromManifold.hpp"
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

// Часть на том же месте, но как отдельное тело: таким её берёт общий поиск.
Body proxyNow(const Body& atStart, const Body& body, Vector3 centre, Quaternion turn) {
    Body proxy = atStart;
    proxy.position = centre + turn.rotate(atStart.position - body.position);
    proxy.orientation = turn * atStart.orientation;
    return proxy;
}

// Пара посреди кадра. Начало осей — центр масс тела A: у float там больше всего знаков.
class PairNow {
public:
    PairNow(const ContactList& list, const Contact& contact, const std::vector<Body>& bodies, const PairTravel& travel)
        : m_placement(*list.placement), m_previous(contact), m_travel(travel), m_bodyA(bodies[size_t(contact.a())]),
          m_bodyB(bodies[size_t(contact.b())]), m_partA(partIndexOf(m_placement, contact.a(), contact.key[2])),
          m_partB(partIndexOf(m_placement, contact.b(), contact.key[3])) {}

    // От центра масс A до центра масс B, м.
    Vector3 between() const { return m_bodyB.position - m_bodyA.position + m_travel.shift; }

    // Закрывают ли часть соседи, которых пара не видит. Призму рельефа и дощечку ведра тело встречает лицом; их бока
    // заслонены соседками, а поиск по одной паре вытолкнул бы его в бок.
    bool isHiddenByNeighbours() const {
        const PartCore& a = m_placement.shapes[m_partA].core;
        const PartCore& b = m_placement.shapes[m_partB].core;
        const bool areBoxes = m_placement.parts[m_partA].isBox() && m_placement.parts[m_partB].isBox();
        return a.facet || b.facet || (a.hull && b.hull && !areBoxes && (m_bodyA.parts || m_bodyB.parts));
    }

    // Как в поиске начала кадра: бруски и круглые тела — короткими путями, прочее — общим поиском.
    bool collide(Contact& found) const {
        const PlacedPart a = placeNow(m_placement.parts[m_partA], m_bodyA, m_previous.key[2], {}, m_travel.turnA);
        const PlacedPart b = placeNow(m_placement.parts[m_partB], m_bodyB, m_previous.key[3], between(),
                                      m_travel.turnB);
        Real separationBound = 0;
        if (a.isBox() && b.isBox()) {
            found.pinnedA = found.pinnedB = true;
            const Within anyDistance{std::numeric_limits<Real>::infinity(), nullptr, separationBound, true};
            return collideBoxes(a, b, anyDistance, &m_previous, found);
        }
        SimplexCache simplex;
        const Within nearby{kSpeculativeDistance, nullptr, separationBound};
        const TouchResult result = collideRound({a, m_placement.shapes[m_partA].core},
                                                {b, m_placement.shapes[m_partB].core}, nearby, &m_previous, simplex,
                                                found);
        return result == TouchResult::Unknown ? collideGeneral(found) : result == TouchResult::Touching;
    }

private:
    bool collideGeneral(Contact& found) const {
        const Body partA = proxyNow(m_placement.proxies[m_partA], m_bodyA, {}, m_travel.turnA);
        const Body partB = proxyNow(m_placement.proxies[m_partB], m_bodyB, between(), m_travel.turnB);
        auto pair = examineIncidentPair(partA, partB, kSpeculativeDistance, kOnBoundary);
        if (!pair) return false;
        pair->partA = m_previous.key[2];
        pair->partB = m_previous.key[3];
        fillFromManifold(found, *pair, proxyNow(m_bodyA, m_bodyA, {}, m_travel.turnA),
                         proxyNow(m_bodyB, m_bodyB, between(), m_travel.turnB), &m_previous);
        return found.pointCount > 0;
    }

    const PartPlacement& m_placement;
    const Contact& m_previous;
    const PairTravel& m_travel;
    const Body& m_bodyA;
    const Body& m_bodyB;
    size_t m_partA, m_partB;
};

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

std::optional<Contact> findContactNow(const ContactList& list, const Contact& contact, const std::vector<Body>& bodies,
                                      const PairTravel& travel) {
    const PairNow pair(list, contact, bodies, travel);
    if (pair.isHiddenByNeighbours()) return std::nullopt;

    Contact found;
    found.key = contact.key;
    found.friction = contact.friction;
    found.restitution = contact.restitution;
    found.isDynamicA = contact.isDynamicA;
    found.isDynamicB = contact.isDynamicB;
    if (!pair.collide(found)) {
        found.pointCount = 0;
        return found;
    }
    inheritImpulses(found, contact, {travel.turnA, travel.turnB, pair.between()});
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
    if (contact.pinnedA && contact.pinnedB && gapNow(contact, travel) > kSpeculativeDistance) return false;

    std::optional<Contact> found = findContactNow(list, contact, bodies, travel);
    if (!found || !found->pointCount) return false;
    returnToFrameStart(*found, travel);
    contact = *found;
    return true;
}

} // namespace kp
