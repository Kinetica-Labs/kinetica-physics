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
#include "ContactNow.hpp"
#include "math/FloatLanes.hpp"

#include <algorithm>
#include <limits>

namespace kp {
namespace {

// Доля наименьшего из наибольших плеч тел: точки, ушедшие дальше, ищутся заново.
constexpr Real kSearchDrift = Real(0.01);
constexpr int kLaneCount = 4;

bool isPressed(const Contact& contact) {
    const std::array<float, 4>& normal = contact.impulse.normal;
    return normal[0] + normal[1] + normal[2] + normal[3] > 0;
}

Vector3 laneOf(const Lanes3& from, int lane) { return {from.x[lane], from.y[lane], from.z[lane]}; }

void setLane(Lanes3& to, int lane, Vector3 from) {
    to.x[lane] = from.x;
    to.y[lane] = from.y;
    to.z[lane] = from.z;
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
