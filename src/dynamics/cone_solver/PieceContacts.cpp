// Касания звеньев посреди кадра: площадки, найденные заново по нынешним позам тел.
//
// Поиск касаний (ContactSearch) видит позы начала кадра. Лёгкое звено натянутой цепи за кадр успевает
// развернуться, и нормаль из начала кадра держит уже не ту грань: звенья входили друг в друга на половину своей
// толщины. Поэтому, когда звенья заметно ушли, площадки их брусков ищутся снова, перед ближайшим толчком. Подшаг
// при этом прежний.
//
// Запись касания в кадре держит плечи и зазоры начала кадра, поэтому найденная площадка приводится к нему.

#include "PieceProblem.hpp"

#include "ConeMath.hpp"
#include "collision/InheritImpulses.hpp"
#include "collision/contact_patch/BoxPatch.hpp"
#include "collision/shapes/ConvexHull.hpp"
#include "math/FloatLanes.hpp"

#include <algorithm>
#include <limits>

namespace kp {

// Что пара тел прошла с начала кадра.
struct PairTravel {
    Quaternion turnA, turnB;
    Vector3 shift; // м: сдвиг центра масс B относительно A

    PairTravel(const BodyState& a, const BodyState& b)
        : turnA(turnOf(a)), turnB(turnOf(b)), shift(toReal(b.deltaPosition - a.deltaPosition)) {}
    Vector3 startArmA(Vector3 arm) const { return turnA.rotateInverse(arm); }
    Vector3 startArmB(Vector3 arm) const { return turnB.rotateInverse(arm); }
    // Сдвиг точки B относительно точки A с начала кадра, м; плечи — нынешние.
    Vector3 pointShift(Vector3 armA, Vector3 armB) const {
        return shift + (armB - startArmB(armB)) - (armA - startArmA(armA));
    }
};

namespace {

// Доля наименьшего из наибольших плеч тел: точки, ушедшие дальше, ищутся заново.
constexpr Real kSearchDrift = Real(0.01);
constexpr int kLaneCount = 4;

bool isPressed(const Contact& contact) {
    const std::array<float, 4>& normal = contact.impulse.normal;
    return normal[0] + normal[1] + normal[2] + normal[3] > 0;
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
    placed.setAxes(pose);
    placed.halfExtents = *boxHalfOf(body, part);
    placed.boundingRadius = placed.halfExtents.length();
    return placed;
}

// Обе ли части касания — бруски.
bool isBetweenBoxes(const Contact& contact, const std::vector<Body>& bodies) {
    return boxHalfOf(bodies[size_t(contact.a())], contact.key[2]) &&
           boxHalfOf(bodies[size_t(contact.b())], contact.key[3]);
}

// Касание тех же брусков там, где тела стоят сейчас: плечи — в нынешних осях, импульсы — от прежнего касания contact.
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

// Приводит плечи и зазоры найденного касания к началу кадра: так их держит запись кадра.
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

} // namespace

bool PieceProblem::areContactsOutdated() const {
    return hasJoints() && m_piece.edgeEnd > m_piece.edgeBegin && m_travelSinceSearch > kSearchDrift * m_smallestArm;
}

// Площадки сочленений стоят первыми и остаются, площадки касаний собираются заново.
void PieceProblem::findContactsAgain() {
    m_solver.coast().applyToPatches();
    storeImpulses();
    const size_t jointCount = jointPatchCount();
    m_origins.resize(jointCount);
    m_solver.patches().resize(jointCount);
    for (size_t i = m_piece.edgeBegin; i < m_piece.edgeEnd; ++i) {
        IslandEdge& link = m_island.edges[i];
        const Contact& contact = contactOf(int(i));
        if (!link.hasBothBodies() || !isBetweenBoxes(contact, m_frame.bodies)) {
            if (link.includedPoints) addPoints(int(i), link.includedPoints, !isPressed(contact));
            continue;
        }
        m_island.keepStart(link, contact);
        // Второе касание той же пары — встреча вписанных шаров (ContactSearch::addMeeting). Площадка найдена заново,
        // и встреча ей не нужна.
        if (i > m_piece.edgeBegin && sameKey(contactOf(int(i) - 1).key, contact.key)) {
            contactOf(int(i)).pointCount = 0;
            link.includeAll(0);
        } else {
            findAgain(int(i));
        }
    }
    assemble();
    m_travelSinceRefresh = std::numeric_limits<Real>::infinity(); // зазоры сверятся с позами перед толчком
    m_travelSinceSearch = 0;
}

void PieceProblem::findAgain(int link) {
    Contact& contact = contactOf(link);
    const PairTravel travel(m_frame.states[size_t(contact.a())], m_frame.states[size_t(contact.b())]);
    contact = findContactNow(contact, m_frame.bodies, travel);
    m_island.edges[link].includeAll(contact.pointCount);
    if (contact.pointCount) addPoints(link, m_island.edges[link].allPoints, !isPressed(contact));
    keepShiftAtSearch(link, travel);
    returnToFrameStart(contact, travel);
}

// Плечи точек касания link — в осях начала кадра; сдвиг, который пара к поиску уже прошла, скольжением точек не
// считается.
void PieceProblem::keepShiftAtSearch(int link, const PairTravel& travel) {
    // Точки одного касания добавлены последними и лежат не больше чем в двух площадках.
    for (size_t i = m_origins.size() - std::min<size_t>(2, m_origins.size()); i < m_origins.size(); ++i) {
        PatchOrigin& origin = m_origins[i];
        for (int lane = 0; lane < kLaneCount; ++lane) {
            if (origin.joint >= 0 || !(origin.live[lane] > 0) || origin.link[lane] != link) continue;
            const Vector3 armA = laneOf(origin.armA, lane);
            const Vector3 armB = laneOf(origin.armB, lane);
            setLane(origin.armA, lane, travel.startArmA(armA));
            setLane(origin.armB, lane, travel.startArmB(armB));
            setLane(origin.shiftAtSearch, lane, travel.pointShift(armA, armB));
        }
    }
}

} // namespace kp
