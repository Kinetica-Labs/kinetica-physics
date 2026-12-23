#include "PointJoints.h"
#include "../body/PoseIntegration.h"
#include <dynamics/time_stepping/Softness.h>
#include <algorithm>
#include <cfloat>

namespace kp::boxstep {
namespace {
using Quat = Rotation<float>;
Quat conjugate(Quat q) { return {-1.0f * q.v, q.w}; }
float dot(Quat a, Quat b) { return a.v.dot(b.v) + a.w * b.w; }
Symmetric<float> sum(const Symmetric<float>& a, const Symmetric<float>& b) {
    return {a.xx + b.xx, a.xy + b.xy, a.xz + b.xz, a.yy + b.yy, a.yz + b.yz, a.zz + b.zz};
}
// Обратная симметричной 3 × 3 через алгебраические дополнения; вырожденная — нуль.
Symmetric<float> inverse(const Symmetric<float>& k) {
    const float cxx = k.yy * k.zz - k.yz * k.yz, cxy = k.xz * k.yz - k.xy * k.zz, cxz = k.xy * k.yz - k.yy * k.xz;
    const float det = k.xx * cxx + k.xy * cxy + k.xz * cxz;
    if (std::abs(det) <= 1000.0f * FLT_MIN) return {};
    const float inv = 1.0f / det;
    return {inv * cxx, inv * cxy, inv * cxz, inv * (k.xx * k.zz - k.xz * k.xz), inv * (k.xy * k.xz - k.xx * k.yz), inv * (k.xx * k.yy - k.xy * k.xy)};
}
// Обратная инерция повёрнутого тела: R S Rᵀ = Σⱼ (R S eⱼ) cⱼᵀ, cⱼ — столбцы R (поворот q).
Symmetric<float> turned(const Symmetric<float>& s, Quat q) {
    const F3 x = q.rotate({1, 0, 0}), y = q.rotate({0, 1, 0}), z = q.rotate({0, 0, 1});
    const F3 ux = s.xx * x + s.xy * y + s.xz * z, uy = s.xy * x + s.yy * y + s.yz * z, uz = s.xz * x + s.yz * y + s.zz * z;
    return {ux.x * x.x + uy.x * y.x + uz.x * z.x, ux.x * x.y + uy.x * y.y + uz.x * z.y, ux.x * x.z + uy.x * y.z + uz.x * z.z,
            ux.y * x.y + uy.y * y.y + uz.y * z.y, ux.y * x.z + uy.y * y.z + uz.y * z.z, ux.z * x.z + uy.z * y.z + uz.z * z.z};
}
// Масса точки: K = (m_A + m_B) E − [r_A]× I_A [r_A]× − [r_B]× I_B [r_B]× (b3SolvePointConstraint).
Symmetric<float> pointMass(const PointJoint& joint, F3 rA, F3 rB) {
    const auto column = [&](F3 e) { return (joint.invMassA + joint.invMassB) * e + joint.inverseInertiaA.apply(rA.cross(e)).cross(rA) + joint.inverseInertiaB.apply(rB.cross(e)).cross(rB); };
    const F3 x = column({1, 0, 0}), y = column({0, 1, 0}), z = column({0, 0, 1});
    return inverse({x.x, x.y, x.z, y.y, y.z, z.z});
}
// Оси запертых поворотов шарнира: ½ R_A (s e + v × e), e = y, z; ошибка — (v_y, v_z) относительного поворота.
F3 across(Quat frameA, Quat turn, PointJoint& joint) {
    const auto axis = [&](F3 e) { return 0.5f * frameA.rotate(turn.w * e + turn.v.cross(e)); };
    joint.perpY = axis({0, 1, 0}), joint.perpZ = axis({0, 0, 1});
    return {turn.v.y, turn.v.z, 0};
}
Quat relative(Quat& frameA, Quat frameB) {
    if (dot(frameA, frameB) < 0) frameB = {-1.0f * frameB.v, -frameB.w}; // угол в [−π, π]
    return product(conjugate(frameA), frameB);
}
// Псевдоугловая скорость к единичному повороту: 2 (1 − s) s* (b3DeltaQuatToRotation).
F3 towardIdentity(Quat q) {
    if (q.w < 0) q = {-1.0f * q.v, -q.w};
    return 2.0f * product(Quat{-1.0f * q.v, 1 - q.w}, conjugate(q)).v;
}
// Мягкость связи на подшаг, как b3Softness: доля ошибки в скорость, доля массы, доля прежнего импульса.
struct Soft {
    float bias, mass, impulse;
};
// Момент импульса запертых поворотов за подшаг, Н·м·с, мир.
F3 turnImpulse(const PointJoint& joint) {
    return joint.turns == TurnLock::acrossAxis ? joint.angular.x * joint.perpY + joint.angular.y * joint.perpZ
         : joint.turns == TurnLock::all       ? joint.angular : F3{};
}

void push(BodyState& a, BodyState& b, const PointJoint& joint, F3 linear, F3 angularA, F3 angularB) {
    a.v = a.v - joint.invMassA * linear, a.w = a.w - joint.inverseInertiaA.apply(angularA);
    b.v = b.v + joint.invMassB * linear, b.w = b.w + joint.inverseInertiaB.apply(angularB);
}

void solveAcross(PointJoint& joint, BodyState& a, BodyState& b, Quat frameA, Quat turn, Soft soft) {
    const Symmetric<float> inverseInertia = sum(joint.inverseInertiaA, joint.inverseInertiaB);
    const F3 error = across(frameA, turn, joint), responseY = inverseInertia.apply(joint.perpY), responseZ = inverseInertia.apply(joint.perpZ);
    const float kxx = joint.perpY.dot(responseY), kyy = joint.perpZ.dot(responseZ), kxy = joint.perpY.dot(responseZ), det = kxx * kyy - kxy * kxy;
    if (std::abs(det) <= 1000.0f * FLT_MIN) return;
    const F3 spin = b.w - a.w;
    const float speedY = spin.dot(joint.perpY) + soft.bias * error.x, speedZ = spin.dot(joint.perpZ) + soft.bias * error.y, inverseDet = 1.0f / det;
    const float changeY = -soft.mass * inverseDet * (kyy * speedY - kxy * speedZ) - soft.impulse * joint.angular.x;
    const float changeZ = -soft.mass * inverseDet * (kxx * speedZ - kxy * speedY) - soft.impulse * joint.angular.y;
    joint.angular.x += changeY, joint.angular.y += changeZ;
    const F3 change = changeY * joint.perpY + changeZ * joint.perpZ;
    push(a, b, joint, {}, change, change);
}
void solveAll(PointJoint& joint, BodyState& a, BodyState& b, Quat frameA, Quat turn, Soft soft) {
    const F3 error = -1.0f * frameA.rotate(towardIdentity(turn));
    const F3 change = -soft.mass * joint.angularMass.apply(b.w - a.w + soft.bias * error) - soft.impulse * joint.angular;
    joint.angular = joint.angular + change;
    push(a, b, joint, {}, change, change);
}
void solvePoint(PointJoint& joint, BodyState& a, BodyState& b, Soft soft, bool refresh) {
    if (refresh) {
        joint.currentArmA = a.deltaRotation.rotate(joint.armA);
        joint.currentArmB = b.deltaRotation.rotate(joint.armB);
        joint.currentMass = pointMass(joint, joint.currentArmA, joint.currentArmB);
    }
    const F3 rA = joint.currentArmA, rB = joint.currentArmB;
    const F3 pointSpeed = b.v + b.w.cross(rB) - a.v - a.w.cross(rA);
    const F3 apart = (b.deltaPosition - a.deltaPosition) + (rB - rA) + joint.deltaCenter;
    const F3 impulse = -soft.mass * joint.currentMass.apply(pointSpeed + soft.bias * apart) - soft.impulse * joint.linear;
    joint.linear = joint.linear + impulse;
    push(a, b, joint, impulse, rA.cross(impulse), rB.cross(impulse));
}

PointJoint prepared(const Joint& source, size_t index, TurnLock turns, const std::vector<Body>& bodies, const StepArray<BodySolverData>& data,
                    const std::vector<Real>& memory) {
    const Body &bodyA = bodies[size_t(source.a)], &bodyB = bodies[size_t(source.b)];
    PointJoint joint;
    joint.a = source.a, joint.b = source.b, joint.index = index, joint.turns = turns;
    joint.writeA = data[size_t(source.a)].dynamic, joint.writeB = data[size_t(source.b)].dynamic;
    joint.invMassA = data[size_t(source.a)].invMass, joint.invMassB = data[size_t(source.b)].invMass;
    joint.inverseInertiaA = joint.startInertiaA = data[size_t(source.a)].inverseInertia;
    joint.inverseInertiaB = joint.startInertiaB = data[size_t(source.b)].inverseInertia;
    joint.angularMass = inverse(sum(joint.inverseInertiaA, joint.inverseInertiaB));
    joint.frameA = narrow(bodyA.orientation * source.frameA), joint.frameB = narrow(bodyB.orientation * source.frameB);
    joint.armA = narrow(bodyA.orientation.rotate(source.anchorA)), joint.armB = narrow(bodyB.orientation.rotate(source.anchorB));
    joint.deltaCenter = narrow(bodyB.position - bodyA.position);
    if (turns == TurnLock::acrossAxis) {
        Quat frame = joint.frameA;
        across(frame, relative(frame, joint.frameB), joint);
    }
    if (memory.size() == 6) {
        joint.linear = narrow(Vector3{memory[0], memory[1], memory[2]});
        joint.angular = narrow(Vector3{memory[3], memory[4], memory[5]});
    }
    return joint;
}
} // namespace

PointJoints::PointJoints(const JointSet& joints, const std::vector<Body>& bodies, const StepArray<BodySolverData>& data,
                         const std::vector<std::vector<Real>>& memory, std::vector<size_t>& rest) {
    for (size_t j = 0; j < joints.size(); ++j) {
        const auto lock = joints[j].pointLock();
        const size_t a = size_t(joints[j].a), b = size_t(joints[j].b);
        const bool still = data[a].invMass == 0 && data[b].invMass == 0;
        if (still && !(bodies[a].isStatic() && bodies[b].isStatic())) continue; // спит: импульсы остаются в памяти
        if (!lock || still) rest.push_back(j);
        else m_joints.push_back(prepared(joints[j], j, *lock, bodies, data, j < memory.size() ? memory[j] : std::vector<Real>{}));
    }
    if (!m_joints.empty()) m_turned.resize(bodies.size()), m_turnedAt.assign(bodies.size(), -1);
}

const Symmetric<float>& PointJoints::inertiaOf(int body, const Symmetric<float>& start, Rotation<float> turn) {
    if (m_turnedAt[size_t(body)] != m_epoch) m_turned[size_t(body)] = turned(start, turn), m_turnedAt[size_t(body)] = m_epoch;
    return m_turned[size_t(body)];
}

void PointJoints::warmStart(StepArray<BodyState>& states) const {
    for (const PointJoint& joint : m_joints) {
        BodyState a = states[size_t(joint.a)], b = states[size_t(joint.b)];
        const F3 rA = a.deltaRotation.rotate(joint.armA), rB = b.deltaRotation.rotate(joint.armB), turn = turnImpulse(joint);
        push(a, b, joint, joint.linear, rA.cross(joint.linear) + turn, rB.cross(joint.linear) + turn);
        if (joint.writeA) states[size_t(joint.a)].v = a.v, states[size_t(joint.a)].w = a.w;
        if (joint.writeB) states[size_t(joint.b)].v = b.v, states[size_t(joint.b)].w = b.w;
    }
}

void PointJoints::solve(StepArray<BodyState>& states, const Step& step, bool useBias) {
    const auto made = Softness::make(std::min(step.jointHz, 0.25f * step.invH), step.jointDamping, step.h);
    const Soft soft = useBias ? Soft{float(made.biasRate), float(made.massScale), float(made.impulseScale)} : Soft{0, 1, 0};
    m_epoch += m_refresh;
    for (PointJoint& joint : m_joints) {
        BodyState a = states[size_t(joint.a)], b = states[size_t(joint.b)];
        if (m_refresh) { // тело, повернувшееся за кадр, отвечает на импульс в своих нынешних осях; неподвижное (инерция нуль) — нет
            if (joint.writeA) joint.inverseInertiaA = inertiaOf(joint.a, joint.startInertiaA, a.deltaRotation);
            if (joint.writeB) joint.inverseInertiaB = inertiaOf(joint.b, joint.startInertiaB, b.deltaRotation);
            if (joint.turns == TurnLock::all) joint.angularMass = inverse(sum(joint.inverseInertiaA, joint.inverseInertiaB));
        }
        if (joint.turns != TurnLock::none) {
            Quat frame = product(a.deltaRotation, joint.frameA);
            const Quat turn = relative(frame, product(b.deltaRotation, joint.frameB));
            if (joint.turns == TurnLock::acrossAxis) solveAcross(joint, a, b, frame, turn, soft);
            if (joint.turns == TurnLock::all) solveAll(joint, a, b, frame, turn, soft);
        }
        solvePoint(joint, a, b, soft, m_refresh);
        if (joint.writeA) states[size_t(joint.a)].v = a.v, states[size_t(joint.a)].w = a.w;
        if (joint.writeB) states[size_t(joint.b)].v = b.v, states[size_t(joint.b)].w = b.w;
    }
    m_refresh = false;
}

void PointJoints::store(std::vector<std::vector<Real>>& memory) const {
    for (const PointJoint& joint : m_joints) {
        const Vector3 linear = real(joint.linear), angular = real(joint.angular);
        memory[joint.index] = {linear.x, linear.y, linear.z, angular.x, angular.y, angular.z};
    }
}
// Тело a получает за подшаг −J и −(r_a × J + L) (push); за кадр — n таких.
void PointJoints::react(const StepArray<BodyState>& states, std::vector<JointReaction>& reactions, int n) const {
    for (const PointJoint& joint : m_joints) {
        const F3 rA = states[size_t(joint.a)].deltaRotation.rotate(joint.armA);
        JointReaction& reaction = reactions[joint.index];
        reaction.known = true;
        reaction.impulse = -Real(n) * real(joint.linear);
        reaction.angularImpulse = -Real(n) * real(rA.cross(joint.linear) + turnImpulse(joint));
    }
}
} // namespace kp::boxstep
