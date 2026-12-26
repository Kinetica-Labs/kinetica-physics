#include "Linkage.hpp"
#include "LinkageStretch.hpp"
#include "MidpointPush.hpp"

#include <algorithm>
#include <cmath>

namespace kp {
namespace {

// block += sign · J_j M⁻¹ J_kᵀ для общего тела: как импульсы сочленения k меняют скорости расхождения у j.
void addResponse(LinkageBlock& block, Real sign, const std::array<Vector3, 6>& momentsJ,
                 const std::array<Vector3, 6>& momentsK, float inverseMass, const Symmetric<float>& inverseInertia) {
    const Matrix3x3 inertia = toReal(inverseInertia);
    for (int k = 0; k < 6; ++k) {
        const Vector3 spin = inertia * momentsK[k];
        for (int i = 0; i < 6; ++i) block[i][k] += sign * momentsJ[i].dot(spin);
    }
    for (int i = 0; i < 3; ++i) block[i][i] += sign * Real(inverseMass);
}

// Тела сочленений members, каждое один раз, по возрастанию номеров.
StepArray<LinkedBody> linkedBodies(const StepArray<int>& members, const StepArray<PointLockRow>& rows,
                                   const std::vector<Body>& bodies, StepArray<BodySolverData>& data) {
    StepArray<int> indices;
    for (const int member : members) {
        indices.push_back(rows[member].a);
        indices.push_back(rows[member].b);
    }
    sortUnique(indices);

    StepArray<LinkedBody> linked(indices.size());
    for (size_t i = 0; i < indices.size(); ++i) {
        const Body& body = bodies[indices[i]];
        linked[i].index = indices[i];
        linked[i].data = &data[indices[i]];
        linked[i].startPose = body.orientation;
        linked[i].orientation = toFloat(body.orientation);
        if (body.hasInfiniteMass()) continue;
        const Vector3 inverse = body.mass.inverseInertia;
        linked[i].inertia = toFloat(Vector3{1 / inverse.x, 1 / inverse.y, 1 / inverse.z});
    }
    return linked;
}

} // namespace

Linkage::Linkage(const StepArray<int>& members, const StepArray<PointLockRow>& rows, const std::vector<Body>& bodies,
                 StepArray<BodySolverData>& data, float h)
    : m_members(members), m_bodies(linkedBodies(members, rows, bodies, data)),
      m_energy(members, rows, m_bodies, bodies, h), m_impulses(members.size()) {
    orderFromEnds(members, rows);
}

// Обход в ширину от первого подвижного тела; исключаются сочленения в обратном порядке, то есть от концов.
void Linkage::orderFromEnds(const StepArray<int>& members, const StepArray<PointLockRow>& rows) {
    const auto localIndex = [&](int body) {
        const auto isBefore = [](const LinkedBody& a, int index) { return a.index < index; };
        return int(std::lower_bound(m_bodies.begin(), m_bodies.end(), body, isBefore) - m_bodies.begin());
    };
    StepArray<StepArray<int>> linksOfBody(m_bodies.size());
    StepArray<LinkedJoint> links;
    for (const int member : members) {
        const LinkedJoint link{member, localIndex(rows[member].a), localIndex(rows[member].b), 0, {}, {}, {}};
        for (const int body : {link.a, link.b})
            if (m_bodies[body].data->isDynamic) linksOfBody[body].push_back(int(links.size()));
        links.push_back(link);
    }

    StepArray<int> order(links.size(), -1); // место сочленения в порядке исключения
    StepArray<int> queue;
    StepArray<char> isVisited(m_bodies.size(), 0);
    const auto visit = [&](int body) {
        if (isVisited[body] || !m_bodies[body].data->isDynamic) return;
        isVisited[body] = 1;
        queue.push_back(body);
    };
    int left = int(links.size());
    visit(links[0].a);
    visit(links[0].b);
    for (size_t head = 0; head < queue.size(); ++head)
        for (const int link : linksOfBody[queue[head]]) {
            if (order[link] < 0) order[link] = --left;
            visit(links[link].a);
            visit(links[link].b);
        }

    m_links.resize(links.size());
    for (size_t i = 0; i < links.size(); ++i) m_links[order[i]] = links[i];
    couple(linksOfBody, order);
}

// Сочленения одного подвижного тела влияют друг на друга: у их пар в матрице есть блоки.
void Linkage::couple(const StepArray<StepArray<int>>& linksOfBody, const StepArray<int>& order) {
    StepArray<StepArray<int>> neighbours(order.size());
    for (const StepArray<int>& group : linksOfBody)
        for (const int one : group)
            for (const int other : group)
                if (order[one] > order[other]) {
                    neighbours[order[other]].push_back(order[one]);
                    m_couplings.emplace_back(order[one], order[other]);
                }
    sortUnique(m_couplings);
    m_matrix.emplace_back(std::move(neighbours));
}

void Linkage::refresh(StepArray<PointLockRow>& rows, const StepArray<BodyState>& states) {
    for (LinkedJoint& link : m_links) refreshAxes(link, rows[link.row], states);
    LinkageMatrix& matrix = m_matrix.front();
    matrix.clear();
    for (size_t j = 0; j < m_links.size(); ++j) {
        const PointLockRow& row = rows[m_links[j].row];
        LinkageBlock& block = matrix.diagonal(int(j));
        const auto momentsA = unitMoments(row.currentArmA, m_links[j].axes);
        const auto momentsB = unitMoments(row.currentArmB, m_links[j].axes);
        if (row.isDynamicA) addResponse(block, 1, momentsA, momentsA, row.inverseMassA, row.inverseInertiaA);
        if (row.isDynamicB) addResponse(block, 1, momentsB, momentsB, row.inverseMassB, row.inverseInertiaB);
        for (int i = 3 + m_links[j].axisCount; i < 6; ++i) block[i][i] = 1; // поворот не заперт: строка пустая
    }
    for (const auto& [j, k] : m_couplings) addCoupling(j, k, rows);
    matrix.factorize();
}

// Общих тел у двух сочленений бывает и два. Импульс действует на тело b с плюсом, на тело a — с минусом.
void Linkage::addCoupling(int j, int k, const StepArray<PointLockRow>& rows) {
    LinkageBlock& block = m_matrix.front().below(j, k);
    const auto addSide = [&](const LinkedJoint& one, const LinkedJoint& other, bool isOneB, bool isOtherB) {
        const PointLockRow& oneRow = rows[one.row];
        const PointLockRow& otherRow = rows[other.row];
        addResponse(block, isOneB == isOtherB ? 1 : -1,
                    unitMoments(isOneB ? oneRow.currentArmB : oneRow.currentArmA, one.axes),
                    unitMoments(isOtherB ? otherRow.currentArmB : otherRow.currentArmA, other.axes),
                    isOneB ? oneRow.inverseMassB : oneRow.inverseMassA,
                    isOneB ? oneRow.inverseInertiaB : oneRow.inverseInertiaA);
    };
    const LinkedJoint& one = m_links[size_t(j)];
    const LinkedJoint& other = m_links[size_t(k)];
    for (const bool isOneB : {false, true})
        for (const bool isOtherB : {false, true}) {
            const int body = isOneB ? one.b : one.a;
            if (body == (isOtherB ? other.b : other.a) && m_bodies[size_t(body)].data->isDynamic)
                addSide(one, other, isOneB, isOtherB);
        }
}

void Linkage::refreshAxes(LinkedJoint& link, PointLockRow& row, const StepArray<BodyState>& states) {
    const BodyState& a = states[row.a];
    const BodyState& b = states[row.b];
    refreshArms(row, a, b);
    link.pointError = pointError(row, a, b);
    if (row.turns == TurnLock::none) return;

    const auto [frame, turn] = jointTurn(row, a, b);
    if (row.turns == TurnLock::acrossAxis) {
        setHingeAxes(frame, turn, row);
        link.axes[0] = row.perpY;
        link.axes[1] = row.perpZ;
        link.axisCount = 2;
        link.turnError = {turn.vectorPart.y, turn.vectorPart.z, 0};
    } else {
        link.axes[0] = {1, 0, 0};
        link.axes[1] = {0, 1, 0};
        link.axes[2] = {0, 0, 1};
        link.axisCount = 3;
        link.turnError = -1.0f * frame.rotate(turnBackToIdentity(turn));
    }
}

void Linkage::push(StepArray<PointLockRow>& rows, StepArray<BodyState>& states, float h) {
    constexpr int kMostRestarts = 6;
    m_energy.beforePush(m_bodies, states);
    for (LinkedBody& body : m_bodies) {
        body.startVelocity = states[body.index].linearVelocity;
        body.startSpin = states[body.index].angularVelocity;
    }
    for (int restart = 0; restart < kMostRestarts; ++restart) {
        const bool isSettled = settlePush(rows, states, h);
        const StepArray<Vector3> least = steadyInertia(rows, h);
        if (isSettled && !isOverstretched(m_bodies, least)) break;
        steady(rows, states, least, Real(1 << restart));
        refresh(rows, states);
        if (restart + 1 == kMostRestarts) settlePush(rows, states, h);
    }
    m_energy.afterPush(m_bodies, states);
}

// Уход зависит от угловых скоростей после толчка, поэтому толчок уточняется, пока поправка заметна. Ответ «нет» —
// поправки перестали убывать: натяжение качает звено быстрее, чем успевает подшаг.
bool Linkage::settlePush(StepArray<PointLockRow>& rows, StepArray<BodyState>& states, float h) {
    constexpr int kMostSolves = 20;
    constexpr Real kSettledRate = Real(1e-5);  // м/с и рад/с
    constexpr Real kRoundingRate = Real(1e-3); // ниже под тяжёлым грузом — округление импульсов во float
    constexpr Real kSlowest = Real(0.3);       // поправка обязана убывать быстрее: медленная прибавляет энергию
    undoPush(rows, states);
    Real first = 0;
    Real previous = 0;
    for (int i = 0; i < kMostSolves; ++i) {
        for (LinkedBody& body : m_bodies) {
            const BodyState& state = states[body.index];
            body.turn = freeTurn(state.angularVelocity, product(state.deltaRotation, body.orientation), *body.data, h);
        }
        const Real rate = solve(rows, states, h);
        if (rate < kSettledRate) return true;
        if (i > 2 && rate > kSlowest * previous) {
            if (rate < kRoundingRate) return true;
            m_energy.returnLoss();
            if (MidpointPush(m_links, m_couplings, m_matrix.front(), m_bodies, rows, h).solve(states)) return true;
            if (rate > first) pushStraight(rows, states);
            return false;
        }
        if (i == 0) first = rate;
        previous = rate;
    }
    return previous < kRoundingRate;
}

// Скорости — какими были до толчка, импульсов нет.
void Linkage::undoPush(StepArray<PointLockRow>& rows, StepArray<BodyState>& states) const {
    for (const LinkedJoint& link : m_links) rows[link.row].linearImpulse = rows[link.row].angularImpulse = {};
    for (const LinkedBody& body : m_bodies) {
        states[body.index].linearVelocity = body.startVelocity;
        states[body.index].angularVelocity = body.startSpin;
    }
}

// Уточнения разошлись: звенья крутятся так быстро, что поправка на дугу больше самой скорости. Толчок без неё только
// гасит расхождение точек, J v = 0, поэтому энергии не прибавляет; разошедшиеся точки сведёт repairRate.
void Linkage::pushStraight(StepArray<PointLockRow>& rows, StepArray<BodyState>& states) {
    undoPush(rows, states);
    solve(rows, states, 0);
}

// Моменты инерции тел, кг·м², при которых натяжение последнего толчка их качает не быстрее, чем успевает подшаг.
StepArray<Vector3> Linkage::steadyInertia(const StepArray<PointLockRow>& rows, float h) const {
    StepArray<Vector3> least(m_bodies.size());
    for (const LinkedJoint& link : m_links) {
        const PointLockRow& row = rows[link.row];
        const Real impulse = toReal(row.linearImpulse).length();
        const auto localArm = [&](int body, Float3 arm) {
            return toReal(m_bodies[body].orientation.rotateInverse(arm));
        };
        least[link.a] += swayInertia(localArm(link.a, row.armA), impulse, h);
        least[link.b] += swayInertia(localArm(link.b, row.armB), impulse, h);
    }
    return least;
}

// Поднимает инерцию тел до margin · least; до конца кадра она такой и останется.
void Linkage::steady(StepArray<PointLockRow>& rows, const StepArray<BodyState>& states, const StepArray<Vector3>& least,
                     Real margin) {
    for (size_t i = 0; i < m_bodies.size(); ++i)
        raiseInertia(*m_bodies[i].data, m_bodies[i].startPose, margin * least[i]);
    for (const LinkedJoint& link : m_links) {
        PointLockRow& row = rows[link.row];
        row.startInertiaA = m_bodies[link.a].data->inverseInertia;
        row.startInertiaB = m_bodies[link.b].data->inverseInertia;
        row.inverseInertiaA = rotatedInertia(row.startInertiaA, states[row.a].deltaRotation);
        row.inverseInertiaB = rotatedInertia(row.startInertiaB, states[row.b].deltaRotation);
    }
}

void Linkage::stop(StepArray<PointLockRow>& rows, StepArray<BodyState>& states) {
    solve(rows, states, 0);
    m_energy.removeGain(m_bodies, states);
    m_energy.store(m_members, rows);
}

// Ответ — наибольшая скорость расхождения до решения.
Real Linkage::solve(StepArray<PointLockRow>& rows, StepArray<BodyState>& states, float h) {
    Real fastest = 0;
    for (size_t j = 0; j < m_links.size(); ++j) {
        const PointLockRow& row = rows[m_links[j].row];
        m_impulses[j] = h > 0 ? averageSeparationRate(m_links[j], row, states, m_bodies, h)
                              : separationRate(m_links[j], row, states);
        for (Real& rate : m_impulses[j]) {
            fastest = std::max(fastest, std::abs(rate));
            rate = -rate;
        }
    }
    m_matrix.front().solve(m_impulses);
    for (size_t j = 0; j < m_links.size(); ++j) {
        const LinkedJoint& link = m_links[j];
        PointLockRow& row = rows[link.row];
        const LinkageRow& impulse = m_impulses[j];
        const Float3 linear{float(impulse[0]), float(impulse[1]), float(impulse[2])};
        const Float3 turns{float(impulse[3]), float(impulse[4]), float(impulse[5])};
        const Float3 angular = turns.x * link.axes[0] + turns.y * link.axes[1] + turns.z * link.axes[2];
        row.linearImpulse = row.linearImpulse + linear;
        if (link.axisCount > 0) row.angularImpulse = row.angularImpulse + turns;
        BodyState a = states[row.a];
        BodyState b = states[row.b];
        applyImpulse(a, b, row, linear, row.currentArmA.cross(linear) + angular,
                     row.currentArmB.cross(linear) + angular);
        storeVelocities(states, row, a, b);
    }
    return fastest;
}

} // namespace kp
