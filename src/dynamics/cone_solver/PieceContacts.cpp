// Касания звеньев посреди кадра: площадки, найденные заново по нынешним позам тел.
//
// Поиск касаний (ContactSearch) видит позы начала кадра. Лёгкое звено натянутой цепи за кадр успевает
// развернуться, и нормаль из начала кадра держит уже не ту грань: звенья входили друг в друга на половину своей
// толщины. Поэтому, когда звенья заметно ушли, их площадки ищутся снова, перед ближайшим толчком. Подшаг
// при этом прежний.
//
// Запись касания в кадре держит плечи и зазоры начала кадра, поэтому найденная площадка приводится к нему.

#include "PieceProblem.hpp"

#include "ConeMath.hpp"
#include "collision/narrowphase/ContactMargin.hpp"
#include "dynamics/ContactNow.hpp"
#include "math/FloatLanes.hpp"

#include <algorithm>
#include <limits>

namespace kp {

namespace {

// Насколько далеко уходят точки, прежде чем касания ищутся заново. Свободные тела — на запас, с которым касания
// найдены: ближе чужая грань ещё не страшна. Звенья под натяжением — на долю наименьшего из наибольших плеч: их
// прижимает друг к другу вся цепь.
constexpr Real kFreeSearchDrift = kSpeculativeDistance;
constexpr Real kJointedSearchDrift = Real(0.01);
constexpr Real kSearchTilt = Real(0.01); // рад: насколько тело опрокидывается у стены до нового поиска
constexpr int kLaneCount = 4;

bool isPressed(const Contact& contact) {
    const std::array<float, 4>& normal = contact.impulse.normal;
    return normal[0] + normal[1] + normal[2] + normal[3] > 0;
}

// Нужен ли паре новый поиск. Стена стоит, и её плоскость верна, пока тело скользит вдоль неё или крутится на месте.
// Опрокинулось — стены касается уже другой угол.
bool hasTilted(const Vector3& normal, const PairTravel& travel) {
    const Real tiltA = (travel.turnA.rotate(normal) - normal).length();
    const Real tiltB = (travel.turnB.rotate(normal) - normal).length();
    return std::max(tiltA, tiltB) > kSearchTilt;
}

} // namespace

bool PieceProblem::areContactsOutdated() const {
    const Real mostTravel = hasJoints() ? kJointedSearchDrift * m_smallestArm : kFreeSearchDrift;
    return m_piece.edgeEnd > m_piece.edgeBegin && m_travelSinceSearch > mostTravel;
}

// Площадки сочленений стоят первыми и остаются, площадки касаний собираются заново.
void PieceProblem::findContactsAgain() {
    m_solver.coast().applyToPatches();
    storeImpulses();
    const size_t jointCount = jointPatchCount();
    m_origins.resize(jointCount);
    m_solver.patches().resize(jointCount);
    bool isPreviousFoundAgain = false;
    for (size_t i = m_piece.edgeBegin; i < m_piece.edgeEnd; ++i) {
        IslandEdge& link = m_island.edges[i];
        Contact& contact = contactOf(int(i));
        // Второе касание той же пары — встреча вписанных шаров (PairTouch::fillBallContact). Если площадка пары найдена
        // заново, встреча ей не нужна.
        if (isPreviousFoundAgain && sameKey(contactOf(int(i) - 1).key, contact.key)) {
            m_island.keepStart(link, contact);
            contact.pointCount = 0;
            link.includeAll(0);
            continue;
        }
        isPreviousFoundAgain = findAgain(int(i));
        if (!isPreviousFoundAgain && link.includedPoints) addPoints(int(i), link.includedPoints, !isPressed(contact));
    }
    assemble();
    m_travelSinceRefresh = std::numeric_limits<Real>::infinity(); // зазоры сверятся с позами перед толчком
    m_travelSinceSearch = 0;
}

// Ответ: найдено ли касание; если нет, верно прежнее.
bool PieceProblem::findAgain(int link) {
    Contact& contact = contactOf(link);
    // Движущуюся опору ведёт DrivenSupports, в общих состояниях её пути нет.
    if (isDriven(m_frame.bodies[size_t(contact.a())]) || isDriven(m_frame.bodies[size_t(contact.b())])) return false;

    const PairTravel travel(m_frame.states[size_t(contact.a())], m_frame.states[size_t(contact.b())]);
    if (!m_island.edges[link].hasBothBodies() && !hasTilted(toReal(contact.normal), travel)) return false;

    const std::optional<Contact> found = findContactNow(m_frame.list, contact, m_frame.bodies, travel);
    if (!found) return false;
    m_island.keepStart(m_island.edges[link], contact);
    contact = *found;
    m_island.edges[link].includeAll(contact.pointCount);
    addPoints(link, m_island.edges[link].allPoints, !isPressed(contact));
    keepShiftAtSearch(link, travel);
    returnToFrameStart(contact, travel);
    return true;
}

// Плечи точек касания link — в осях начала кадра; сдвиг, который пара к поиску уже прошла, скольжением точек не
// считается. По круглому телу точка катится, а не поворачивается с ним: её плечо остаётся нынешним.
void PieceProblem::keepShiftAtSearch(int link, const PairTravel& travel) {
    const Contact& contact = contactOf(link);
    // Точки одного касания добавлены последними и лежат не больше чем в двух площадках.
    for (size_t i = m_origins.size() - std::min<size_t>(2, m_origins.size()); i < m_origins.size(); ++i) {
        PatchOrigin& origin = m_origins[i];
        for (int lane = 0; lane < kLaneCount; ++lane) {
            if (origin.joint >= 0 || !(origin.live[lane] > 0) || origin.link[lane] != link) continue;
            const Vector3 armA = laneOf(origin.armA, lane);
            const Vector3 armB = laneOf(origin.armB, lane);
            const Vector3 startA = contact.pinnedA ? travel.startArmA(armA) : armA;
            const Vector3 startB = contact.pinnedB ? travel.startArmB(armB) : armB;
            setLane(origin.armA, lane, startA);
            setLane(origin.armB, lane, startB);
            setLane(origin.shiftAtSearch, lane, travel.shift + (armB - startB) - (armA - startA));
        }
    }
}

} // namespace kp
