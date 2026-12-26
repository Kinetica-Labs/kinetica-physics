#include "MidpointPush.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace kp {
namespace {

Float3 narrow(Real3 v) { return {float(v.x), float(v.y), float(v.z)}; }

Matrix3 matrixOf(const Symmetric<float>& inertia) {
    const Symmetric<Real> s = widen(inertia);
    return {{s.xx, s.xy, s.xz}, {s.xy, s.yy, s.yz}, {s.xz, s.yz, s.zz}};
}

Matrix3 product(const Matrix3& a, const Matrix3& b) {
    const auto rowOf = [&](Real3 row) { return row.x * b.x + row.y * b.y + row.z * b.z; };
    return {rowOf(a.x), rowOf(a.y), rowOf(a.z)};
}

Matrix3 inverse(const Matrix3& m) {
    const Real3 first{m.x.x, m.y.x, m.z.x}, second{m.x.y, m.y.y, m.z.y}, third{m.x.z, m.y.z, m.z.z};
    const Real scale = 1 / first.dot(second.cross(third));
    return {scale * second.cross(third), scale * third.cross(first), scale * first.cross(second)};
}

} // namespace

MidpointPush::MidpointPush(const StepArray<LinkedJoint>& joints, const StepArray<std::pair<int, int>>& couplings,
                           const LinkageMatrix& pattern, StepArray<LinkedBody>& bodies, StepArray<PointLockRow>& rows,
                           float h)
    : m_joints(joints), m_couplings(couplings), m_pattern(pattern), m_bodies(bodies), m_rows(rows), m_h(h),
      m_moving(bodies.size()), m_impulses(joints.size()), m_rates(joints.size()), m_change(joints.size()) {
    for (size_t i = 0; i < bodies.size(); ++i) {
        m_moving[i].velocity = widen(bodies[i].startVelocity);
        m_moving[i].spin = widen(bodies[i].startSpin);
    }
    for (const LinkedJoint& joint : joints) {
        const PointLockRow& row = rows[joint.row];
        m_moving[size_t(joint.a)].inverseInertia = matrixOf(row.inverseInertiaA);
        m_moving[size_t(joint.b)].inverseInertia = matrixOf(row.inverseInertiaB);
    }
}

// Метод Ньютона: у скоростей и импульсов два условия — точки сходятся к концу подшага, а скорости отличаются от
// начальных ровно на импульсы. Проскочив решение, метод иногда расходится до бесконечности:
// тогда всё остаётся, каким было до него.
bool MidpointPush::solve(StepArray<BodyState>& states) {
    constexpr int kMostRounds = 15;
    constexpr Real kSettledRate = Real(2e-5);  // м/с и рад/с: на пределе точности float
    constexpr Real kRoundingRate = Real(1e-3); // с таким расхождением толчок ещё годится
    StepArray<BodyState> before;
    for (const LinkedBody& body : m_bodies) before.push_back(states[body.index]);
    for (int round = 0; isBounded(); ++round) {
        writeVelocities(states);
        const Real rate = measureRates(states);
        gatherImpulses();
        const Real miss = std::max(measureMisses(), rate);
        if (miss < kSettledRate || (round == kMostRounds && rate < kRoundingRate)) {
            storeImpulses();
            return true;
        }
        if (round == kMostRounds) break;
        TurnedLinkageMatrix matrix(m_pattern);
        buildMatrix(matrix);
        matrix.factorize();
        prepareChange();
        matrix.solve(m_change);
        applyChange();
    }
    for (size_t i = 0; i < m_bodies.size(); ++i) states[m_bodies[i].index] = before[i];
    return false;
}

// Скорости ещё представимы во float; nan сравнение не проходит.
bool MidpointPush::isBounded() const {
    constexpr Real kLargestSquared = std::numeric_limits<float>::max();
    for (const MovingBody& body : m_moving)
        if (!(body.velocity.dot(body.velocity) + body.spin.dot(body.spin) < kLargestSquared)) return false;
    return true;
}

std::array<MidpointPush::Side, 2> MidpointPush::sidesOf(const LinkedJoint& joint) const {
    const PointLockRow& row = m_rows[joint.row];
    return {Side{joint.a, -1, row.currentArmA}, Side{joint.b, 1, row.currentArmB}};
}

// На сколько конец плеча уйдёт за подшаг, м.
Float3 MidpointPush::armShift(const Side& side) const {
    const Float3 spin = m_bodies[size_t(side.body)].turn.middle;
    return m_h * (spin.cross(side.arm) + turnDrift(spin, side.arm, m_h));
}

void MidpointPush::writeVelocities(StepArray<BodyState>& states) {
    for (size_t i = 0; i < m_bodies.size(); ++i) {
        LinkedBody& body = m_bodies[i];
        BodyState& state = states[body.index];
        if (body.data->isDynamic) {
            state.linearVelocity = narrow(m_moving[i].velocity);
            state.angularVelocity = narrow(m_moving[i].spin);
        }
        body.turn = freeTurn(state.angularVelocity, product(state.deltaRotation, body.orientation), *body.data, m_h);
    }
}

// Ответ — наибольшая скорость расхождения, м/с или рад/с.
Real MidpointPush::measureRates(const StepArray<BodyState>& states) {
    Real fastest = 0;
    for (size_t j = 0; j < m_joints.size(); ++j) {
        m_rates[j] = averageSeparationRate(m_joints[j], m_rows[m_joints[j].row], states, m_bodies, m_h);
        for (int i = 0; i < m_joints[j].rowCount(); ++i) fastest = std::max(fastest, std::abs(m_rates[j][size_t(i)]));
    }
    return fastest;
}

// Импульсы и моменты сочленений на телах. Плечо r середины подшага зависит от вращения: ∂(r × p)/∂ω · δω =
// ½ h (δω × r₁) × p, где r₁ — плечо в конце. Натянутое звено от этого только жёстче.
void MidpointPush::gatherImpulses() {
    for (MovingBody& body : m_moving) {
        body.force = body.torque = {};
        body.stiffness = {};
    }
    for (size_t j = 0; j < m_joints.size(); ++j) {
        const LinkedJoint& joint = m_joints[j];
        const LinkageRow& impulse = m_impulses[j];
        Real3 turn{};
        for (int k = 0; k < joint.axisCount; ++k) turn = turn + impulse[size_t(3 + k)] * widen(joint.axes[k]);
        for (const Side& side : sidesOf(joint)) {
            MovingBody& body = m_moving[size_t(side.body)];
            const Float3 shift = armShift(side);
            const Real3 end = widen(side.arm + shift);
            const Real3 push = side.sign * Real3{impulse[0], impulse[1], impulse[2]};
            body.force = body.force + push;
            body.torque = body.torque + widen(side.arm + 0.5f * shift).cross(push) + side.sign * turn;
            const Real half = Real(m_h) / 2;
            const Real along = end.dot(push);
            body.stiffness.x = body.stiffness.x + half * (Real3{along, 0, 0} - end.x * push);
            body.stiffness.y = body.stiffness.y + half * (Real3{0, along, 0} - end.y * push);
            body.stiffness.z = body.stiffness.z + half * (Real3{0, 0, along} - end.z * push);
        }
    }
}

// Ответ — наибольшая недостача скорости, м/с или рад/с.
Real MidpointPush::measureMisses() {
    Real largestSquared = 0;
    for (size_t i = 0; i < m_moving.size(); ++i) {
        const LinkedBody& linked = m_bodies[i];
        if (!linked.data->isDynamic) continue;
        MovingBody& body = m_moving[i];
        Matrix3 stiffened = product(body.inverseInertia, body.stiffness);
        stiffened.x.x += 1;
        stiffened.y.y += 1;
        stiffened.z.z += 1;
        const Matrix3 softened = inverse(stiffened);
        body.response = product(softened, body.inverseInertia);
        body.velocityMiss = widen(linked.startVelocity) + Real(linked.data->inverseMass) * body.force - body.velocity;
        body.spinMiss = softened.apply(widen(linked.startSpin) + body.inverseInertia.apply(body.torque) - body.spin);
        largestSquared = std::max({largestSquared, body.velocityMiss.dot(body.velocityMiss),
                                   body.spinMiss.dot(body.spinMiss)});
    }
    return sqrt(largestSquared);
}

void MidpointPush::buildMatrix(TurnedLinkageMatrix& matrix) const {
    for (size_t j = 0; j < m_joints.size(); ++j) {
        LinkageBlock& block = matrix.diagonal(int(j));
        addResponse(block, m_joints[j], m_joints[j]);
        for (int i = m_joints[j].rowCount(); i < 6; ++i) block[size_t(i)][size_t(i)] = 1; // поворот не заперт
    }
    for (const auto& [j, k] : m_couplings) {
        addResponse(matrix.below(j, k), m_joints[size_t(j)], m_joints[size_t(k)]);
        addResponse(matrix.above(j, k), m_joints[size_t(k)], m_joints[size_t(j)]);
    }
}

// Как импульсы сочленения other, приложенные к плечам середины, меняют расхождение сочленения one в конце подшага.
void MidpointPush::addResponse(LinkageBlock& block, const LinkedJoint& one, const LinkedJoint& other) const {
    for (const Side& measured : sidesOf(one))
        for (const Side& pushed : sidesOf(other)) {
            if (measured.body != pushed.body || !isDynamic(measured)) continue;
            const Real sign = measured.sign * pushed.sign;
            const auto rates = unitMoments(measured.arm + armShift(measured), one.axes);
            const auto moments = unitMoments(pushed.arm + 0.5f * armShift(pushed), other.axes);
            for (size_t k = 0; k < size_t(other.rowCount()); ++k) {
                const Real3 spin = m_moving[size_t(measured.body)].response.apply(moments[k]);
                for (size_t i = 0; i < size_t(one.rowCount()); ++i) block[i][k] += sign * rates[i].dot(spin);
            }
            const Real inverseMass = m_bodies[size_t(measured.body)].data->inverseMass;
            for (size_t i = 0; i < 3; ++i) block[i][i] += sign * inverseMass;
        }
}

// Правая часть: расхождение, которое останется, когда скорости получат недостающее.
void MidpointPush::prepareChange() {
    for (size_t j = 0; j < m_joints.size(); ++j) {
        const LinkedJoint& joint = m_joints[j];
        m_change[j] = {};
        for (size_t i = 0; i < size_t(joint.rowCount()); ++i) m_change[j][i] = -m_rates[j][i];
        for (const Side& side : sidesOf(joint)) {
            const MovingBody& body = m_moving[size_t(side.body)];
            const auto rates = unitMoments(side.arm + armShift(side), joint.axes);
            const Real linear[3] = {body.velocityMiss.x, body.velocityMiss.y, body.velocityMiss.z};
            for (size_t i = 0; i < size_t(joint.rowCount()); ++i)
                m_change[j][i] -= side.sign * ((i < 3 ? linear[i] : 0) + rates[i].dot(body.spinMiss));
        }
    }
}

void MidpointPush::applyChange() {
    for (MovingBody& body : m_moving) {
        body.velocity = body.velocity + body.velocityMiss;
        body.spin = body.spin + body.spinMiss;
    }
    for (size_t j = 0; j < m_joints.size(); ++j) {
        const LinkageRow& change = m_change[j];
        for (size_t i = 0; i < 6; ++i) m_impulses[j][i] += change[i];
        for (const Side& side : sidesOf(m_joints[j])) {
            if (!isDynamic(side)) continue;
            MovingBody& body = m_moving[size_t(side.body)];
            const auto moments = unitMoments(side.arm + 0.5f * armShift(side), m_joints[j].axes);
            Real3 torque{};
            for (size_t k = 0; k < size_t(m_joints[j].rowCount()); ++k) torque = torque + change[k] * moments[k];
            const Real inverseMass = m_bodies[size_t(side.body)].data->inverseMass;
            body.velocity = body.velocity + (side.sign * inverseMass) * Real3{change[0], change[1], change[2]};
            body.spin = body.spin + side.sign * body.response.apply(torque);
        }
    }
}

void MidpointPush::storeImpulses() {
    for (size_t j = 0; j < m_joints.size(); ++j) {
        PointLockRow& row = m_rows[m_joints[j].row];
        const LinkageRow& impulse = m_impulses[j];
        row.linearImpulse = {float(impulse[0]), float(impulse[1]), float(impulse[2])};
        row.angularImpulse = {float(impulse[3]), float(impulse[4]), float(impulse[5])};
    }
}

} // namespace kp
