// Проверки острова по сдвигам тел без решения и деление острова на куски; устройство — в IslandGraph.h.

#include "IslandGraph.h"

#include <algorithm>
#include <numeric>

namespace kp {
namespace {

// Как поворот angular = {x, y, z, 0} меняет зазоры четырёх точек: (r × n) · θ; armCrossNormal[компонента][точка].
Float4 dotAngular(const Float4 (&armCrossNormal)[3], const Float4& angular) {
    return armCrossNormal[0] * angular[0] + armCrossNormal[1] * angular[1] + armCrossNormal[2] * angular[2];
}

// Наименьшая доля сдвига, на которой зазор одной из точек маски points станет меньше margin; 1 — ни одной.
// Тело, уходящее от соседа, останавливается на доле stop своего сдвига, идущее к нему — доходит до конца.
// byA и byB — на сколько за весь сдвиг зазор меняют тела A и B, closing — их сближение, room — зазор сверх margin:
//   room + t · (byA + byB) при t ≤ stop;   room + stop · (byA + byB) + (t − stop) · closing при t > stop.
float meetsAt(const IslandEdge& edge, unsigned points, const Displacement& moveA, const Displacement& moveB,
              float stopA, float stopB, float margin) {
    float earliest = 1;
    if (!points) return earliest;
    const Float4 byA = edge.separationChange(moveA, {});
    const Float4 byB = edge.separationChange({}, moveB);
    for (int k = 0; k < 4; ++k) {
        if (!(points >> k & 1)) continue;
        const float room = std::max(0.0f, edge.separation[k] - margin);
        const float pace = byA[k] + byB[k];
        // Когда сближаются оба тела, closing = pace, и остановка на ответ не влияет.
        const float stop = byA[k] > 0 ? stopA : stopB;
        const float closing = std::min(byA[k], 0.0f) + std::min(byB[k], 0.0f);
        const float roomAtStop = room + stop * pace;
        if (roomAtStop < 0)
            earliest = std::min(earliest, room / -pace);
        else if (roomAtStop + (1 - stop) * closing < 0)
            earliest = std::min(earliest, stop + roomAtStop / -closing);
    }
    return earliest;
}

// Устойчивая сортировка подсчётом по группам placeOf(item); end — нули на входе и концы групп на выходе.
template<class Item, class PlaceOf>
void groupByPlace(StepArray<Item>& items, const PlaceOf& placeOf, StepArray<size_t>& end) {
    for (const Item& item : items) ++end[placeOf(item)];
    std::partial_sum(end.begin(), end.end(), end.begin());
    StepArray<Item> sorted(items.size());
    for (size_t i = items.size(); i-- > 0;) sorted[--end[placeOf(items[i])]] = items[i];
    for (size_t k = 0; k + 1 < end.size(); ++k) end[k] = end[k + 1]; // начало группы — конец предыдущей
    end.back() = items.size();
    items.swap(sorted);
}

} // namespace

void IslandEdge::resetSeparations(const Contact& from) {
    for (int k = 0; k < 4; ++k) separation[k] = from.points[k].separation;
}

void IslandEdge::readGeometry(const Contact& from) {
    const Float3 n = from.normal;
    normal = Float4{n.x, n.y, n.z, 0};
    resetSeparations(from);
    for (int k = 0; k < 4; ++k) {
        const Float3 crossA = from.points[k].armA.cross(n);
        const Float3 crossB = from.points[k].armB.cross(n);
        armCrossNormalA[0][k] = crossA.x;
        armCrossNormalA[1][k] = crossA.y;
        armCrossNormalA[2][k] = crossA.z;
        armCrossNormalB[0][k] = crossB.x;
        armCrossNormalB[1][k] = crossB.y;
        armCrossNormalB[2][k] = crossB.z;
    }
}

// Δзазор = n · (ΔxB − ΔxA) + (rB × n) · θB − (rA × n) · θA; Δx — сдвиг тела, θ — его малый поворот.
Float4 IslandEdge::separationChange(const Displacement& moveA, const Displacement& moveB) const {
    const Float4 along = normal * (moveB.linear - moveA.linear);
    return along[0] + along[1] + along[2] +
           (dotAngular(armCrossNormalB, moveB.angular) - dotAngular(armCrossNormalA, moveA.angular));
}

unsigned IslandEdge::pointsBelow(const Float4& separation, float margin) {
    const auto under = separation < Float4{margin, margin, margin, margin}; // «да» — все биты числа единицы
    return unsigned(under[0] & 1) | unsigned(under[1] & 2) | unsigned(under[2] & 4) | unsigned(under[3] & 8);
}

bool IslandGraph::findJoiningPoints(const Piece& piece, size_t stage, float margin) {
    unsigned any = 0;
    for (size_t i = piece.edgeBegin; i < piece.edgeEnd; ++i) {
        IslandEdge& edge = edges[i];
        edge.joiningPoints = 0;
        if (!edge.excludedPoints()) continue;
        edge.shiftedSeparation = edge.separation +
                                 edge.separationChange(displacement(stage, edge.a), displacement(stage, edge.b));
        edge.joiningPoints = IslandEdge::pointsBelow(edge.shiftedSeparation, margin) & edge.excludedPoints();
        any |= edge.joiningPoints;
    }
    return any != 0;
}

void IslandGraph::acceptCheckedShift(const Piece& piece) {
    for (size_t i = piece.edgeBegin; i < piece.edgeEnd; ++i)
        if (edges[i].excludedPoints()) edges[i].separation = edges[i].shiftedSeparation;
}

// Зазор меняется по прямой и обращается в нуль при t = зазор / (зазор − зазор после сдвига).
float IslandGraph::safeFraction(const Piece& piece, size_t stage) {
    float fraction = 1;
    if (!findJoiningPoints(piece, stage, 0)) return fraction;
    for (size_t i = piece.edgeBegin; i < piece.edgeEnd; ++i) {
        const IslandEdge& edge = edges[i];
        for (int k = 0; k < 4; ++k) {
            if (!(edge.joiningPoints >> k & 1)) continue;
            const float touchAt = edge.separation[k] / (edge.separation[k] - edge.shiftedSeparation[k]);
            fraction = std::min(fraction, std::max(0.0f, touchAt));
        }
    }
    return fraction;
}

// Тело, что остановится позже, встретит остановившееся раньше и встанет у него. Касание, где сойдётся хоть
// одна точка вне задачи, входит в неё целиком. Ответ — стоит ли обойти касания ещё раз.
bool IslandGraph::propagateStop(IslandEdge& edge, StepArray<float>& stops, size_t stage, float margin) {
    float& stopA = stops[edge.a + 1];
    float& stopB = stops[edge.b + 1];
    if (stopA == stopB) return false;
    const Displacement& moveA = displacement(stage, edge.a);
    const Displacement& moveB = displacement(stage, edge.b);
    bool changed = false;
    float when = meetsAt(edge, edge.includedPoints, moveA, moveB, stopA, stopB, margin);
    if (const float sooner = meetsAt(edge, edge.excludedPoints(), moveA, moveB, stopA, stopB, margin); sooner < 1) {
        when = std::min(when, sooner);
        edge.includedPoints = edge.allPoints;
        changed = true;
    }
    constexpr float kStopTolerance = 1 / 64.0f; // доли сдвига: меньшая поправка остановки нового обхода не требует
    float& later = stopA < stopB ? stopB : stopA;
    if (std::min(stopA, stopB) <= when && when < later) {
        changed |= when < later - kStopTolerance;
        later = when;
    }
    return changed;
}

// stops — по телам со второго места, на первом — тело без массы: доля сдвига, на которой тело остановится;
// 0 — лежит, 1 — не остановится.
void IslandGraph::includeContactsOfFollowers(size_t stage, float margin) {
    StepArray<float> stops(m_row, 1.0f);
    stops[0] = 0;
    for (size_t b = 0; b < members.size(); ++b) {
        if (!members[b].wasSupported) continue;
        stops[b + 1] = 0;
        displacement(stage, int(b)) = {}; // лежащее тело не сдвигается
    }
    for (bool changed = true; changed;) {
        changed = false;
        for (IslandEdge& edge : edges) changed |= propagateStop(edge, stops, stage, margin);
    }
}

void IslandGraph::keepStart(const IslandEdge& link, const Contact& contact) {
    if (std::find(m_startOf.begin(), m_startOf.end(), link.contact) != m_startOf.end()) return;
    m_startOf.push_back(link.contact);
    m_startContacts.emplace_back() = contact;
}

void IslandGraph::returnToStart(IslandEdge& link, Contact& contact) {
    const auto found = std::find(m_startOf.begin(), m_startOf.end(), link.contact);
    if (found != m_startOf.end()) {
        contact = m_startContacts[size_t(found - m_startOf.begin())];
        link.includeAll(contact.pointCount);
    }
    link.resetSeparations(contact);
}

// Каждое тело — к меньшему из связанных с ним: корень куска — его первое тело.
size_t IslandGraph::labelPieces() {
    StepArray<int> parent(members.size());
    std::iota(parent.begin(), parent.end(), 0);
    const auto root = [&](int member) { // путь к корню сжимается пополам
        for (; parent[member] != member; member = parent[member]) parent[member] = parent[parent[member]];
        return member;
    };
    const auto unite = [&](int one, int other) {
        const int a = root(one);
        const int b = root(other);
        parent[std::max(a, b)] = std::min(a, b);
    };
    for (const IslandEdge& edge : edges)
        if (edge.includedPoints && edge.hasBothBodies()) unite(edge.a, edge.b);
    for (const IslandJoint& joint : joints)
        if (joint.a >= 0 && joint.b >= 0) unite(joint.a, joint.b);
    int count = 0;
    for (size_t b = 0; b < members.size(); ++b)
        members[b].piece = parent[b] == int(b) ? count++ : members[root(int(b))].piece; // корень — новый кусок
    return size_t(count);
}

void IslandGraph::splitIntoPieces() {
    membersByPiece.resize(members.size());
    std::iota(membersByPiece.begin(), membersByPiece.end(), 0);
    pieces.assign(1, {0, members.size(), 0, edges.size(), 0, joints.size()});
    if (const size_t count = members.size() > 1 ? labelPieces() : 1; count > 1) {
        StepArray<size_t> bodyEnd(count, 0);
        StepArray<size_t> edgeEnd(count + 1, 0); // последняя группа — мосты
        groupByPlace(membersByPiece, [&](int member) { return size_t(members[member].piece); }, bodyEnd);
        // Касание тела без массы — в куске второго тела; между телами разных кусков — мост, последняя группа.
        const auto pieceOfEdge = [&](const IslandEdge& edge) {
            const int pieceOfA = members[edge.a < 0 ? edge.b : edge.a].piece;
            const int pieceOfB = members[edge.b < 0 ? edge.a : edge.b].piece;
            return pieceOfA == pieceOfB ? size_t(pieceOfA) : count;
        };
        groupByPlace(edges, pieceOfEdge, edgeEnd);
        StepArray<size_t> jointEnd(count, 0);
        const auto pieceOfJoint = [&](const IslandJoint& joint) {
            return size_t(members[joint.a < 0 ? joint.b : joint.a].piece);
        };
        groupByPlace(joints, pieceOfJoint, jointEnd);
        pieces.clear();
        for (size_t k = 0; k < count; ++k)
            pieces.push_back({k ? bodyEnd[k - 1] : 0, bodyEnd[k], k ? edgeEnd[k - 1] : 0, edgeEnd[k],
                              k ? jointEnd[k - 1] : 0, jointEnd[k]});
    }
    for (const Piece& piece : pieces)
        for (size_t i = piece.bodyBegin; i < piece.bodyEnd; ++i)
            members[membersByPiece[i]].indexInPiece = int(i - piece.bodyBegin);
}

} // namespace kp
