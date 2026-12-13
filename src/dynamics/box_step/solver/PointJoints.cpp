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
Symmetric<float> inverse(const Symmetric<float>& k) {
    const float cxx = k.yy * k.zz - k.yz * k.yz, cxy = k.xz * k.yz - k.xy * k.zz, cxz = k.xy * k.yz - k.yy * k.xz;
    const float det = k.xx * cxx + k.xy * cxy + k.xz * cxz;
    if (std::abs(det) <= 1000.0f * FLT_MIN) return {};
    const float inv = 1.0f / det;
    return {inv * cxx, inv * cxy, inv * cxz, inv * (k.xx * k.zz - k.xz * k.xz), inv * (k.xy * k.xz - k.xx * k.yz), inv * (k.xx * k.yy - k.xy * k.xy)};
}
// Масса точки: K = (m_A + m_B) E − [r_A]× I_A [r_A]× − [r_B]× I_B [r_B]× (b3SolvePointConstraint).
Symmetric<float> pointMass(const PointJoint& p, F3 rA, F3 rB) {
    const auto column = [&](F3 e) { return (p.mA + p.mB) * e + p.iA.apply(rA.cross(e)).cross(rA) + p.iB.apply(rB.cross(e)).cross(rB); };
    const F3 x = column({1, 0, 0}), y = column({0, 1, 0}), z = column({0, 0, 1});
    return inverse({x.x, x.y, x.z, y.y, y.z, z.z});
}
// Оси запертых поворотов шарнира: ½ R_A (s e + v × e), e = y, z; ошибка — (v_y, v_z) относительного поворота.
F3 across(Quat qa, Quat rel, PointJoint& p) {
    const auto axis = [&](F3 e) { return 0.5f * qa.rotate(rel.w * e + rel.v.cross(e)); };
    p.perpY = axis({0, 1, 0}), p.perpZ = axis({0, 0, 1});
    return {rel.v.y, rel.v.z, 0};
}
Quat relative(Quat& qa, Quat qb) {
    if (dot(qa, qb) < 0) qb = {-1.0f * qb.v, -qb.w}; // угол в [−π, π]
    return product(conjugate(qa), qb);
}
// Псевдоугловая скорость к единичному повороту: 2 (1 − s) s* (b3DeltaQuatToRotation).
F3 towardIdentity(Quat q) {
    if (q.w < 0) q = {-1.0f * q.v, -q.w};
    return 2.0f * product(Quat{-1.0f * q.v, 1 - q.w}, conjugate(q)).v;
}
struct Soft {
    float bias, mass, impulse;
};
void push(BodyState& a, BodyState& b, const PointJoint& p, F3 linear, F3 angularA, F3 angularB) {
    a.v = a.v - p.mA * linear, a.w = a.w - p.iA.apply(angularA);
    b.v = b.v + p.mB * linear, b.w = b.w + p.iB.apply(angularB);
}

void solveAcross(PointJoint& p, BodyState& a, BodyState& b, Quat qa, Quat rel, Soft s) {
    const F3 c = across(qa, rel, p), sumI_y = sum(p.iA, p.iB).apply(p.perpY), sumI_z = sum(p.iA, p.iB).apply(p.perpZ);
    const float kxx = p.perpY.dot(sumI_y), kyy = p.perpZ.dot(sumI_z), kxy = p.perpY.dot(sumI_z), det = kxx * kyy - kxy * kxy;
    if (std::abs(det) <= 1000.0f * FLT_MIN) return;
    const F3 w = b.w - a.w;
    const float rx = w.dot(p.perpY) + s.bias * c.x, ry = w.dot(p.perpZ) + s.bias * c.y, inv = 1.0f / det;
    const float dx = -s.mass * inv * (kyy * rx - kxy * ry) - s.impulse * p.angular.x;
    const float dy = -s.mass * inv * (kxx * ry - kxy * rx) - s.impulse * p.angular.y;
    p.angular.x += dx, p.angular.y += dy;
    const F3 turn = dx * p.perpY + dy * p.perpZ;
    push(a, b, p, {}, turn, turn);
}
void solveAll(PointJoint& p, BodyState& a, BodyState& b, Quat qa, Quat rel, Soft s) {
    const F3 c = -1.0f * qa.rotate(towardIdentity(rel));
    const F3 turn = -s.mass * p.angularMass.apply(b.w - a.w + s.bias * c) - s.impulse * p.angular;
    p.angular = p.angular + turn;
    push(a, b, p, {}, turn, turn);
}
void solvePoint(PointJoint& p, BodyState& a, BodyState& b, Soft s) {
    const F3 rA = a.deltaRotation.rotate(p.armA), rB = b.deltaRotation.rotate(p.armB);
    const F3 cdot = b.v + b.w.cross(rB) - a.v - a.w.cross(rA);
    const F3 apart = (b.deltaPosition - a.deltaPosition) + (rB - rA) + p.deltaCenter;
    const F3 impulse = -s.mass * pointMass(p, rA, rB).apply(cdot + s.bias * apart) - s.impulse * p.linear;
    p.linear = p.linear + impulse;
    push(a, b, p, impulse, rA.cross(impulse), rB.cross(impulse));
}

PointJoint prepared(const Joint& j, size_t index, TurnLock turns, const std::vector<Body>& bodies, const StepArray<BodySolverData>& data,
                    const std::vector<Real>& memory) {
    const Body &bodyA = bodies[size_t(j.a)], &bodyB = bodies[size_t(j.b)];
    PointJoint p;
    p.a = j.a, p.b = j.b, p.index = index, p.turns = turns;
    p.writeA = data[size_t(j.a)].dynamic, p.writeB = data[size_t(j.b)].dynamic;
    p.mA = data[size_t(j.a)].invMass, p.mB = data[size_t(j.b)].invMass;
    p.iA = data[size_t(j.a)].inverseInertia, p.iB = data[size_t(j.b)].inverseInertia;
    p.angularMass = inverse(sum(p.iA, p.iB));
    p.frameA = narrow(bodyA.orientation * j.frameA), p.frameB = narrow(bodyB.orientation * j.frameB);
    p.armA = narrow(bodyA.orientation.rotate(j.anchorA)), p.armB = narrow(bodyB.orientation.rotate(j.anchorB));
    p.deltaCenter = narrow(bodyB.position - bodyA.position);
    if (turns == TurnLock::acrossAxis) {
        Quat qa = p.frameA;
        across(qa, relative(qa, p.frameB), p);
    }
    if (memory.size() == 6) {
        p.linear = narrow(Vector3{memory[0], memory[1], memory[2]});
        p.angular = narrow(Vector3{memory[3], memory[4], memory[5]});
    }
    return p;
}
} // namespace

PointJoints::PointJoints(const JointSet& joints, const std::vector<Body>& bodies, const StepArray<BodySolverData>& data,
                         const std::vector<std::vector<Real>>& memory, std::vector<size_t>& rest) {
    for (size_t j = 0; j < joints.size(); ++j) {
        const auto lock = joints[j].pointLock();
        const bool still = data[size_t(joints[j].a)].invMass == 0 && data[size_t(joints[j].b)].invMass == 0;
        if (!lock || still) rest.push_back(j);
        else m_joints.push_back(prepared(joints[j], j, *lock, bodies, data, j < memory.size() ? memory[j] : std::vector<Real>{}));
    }
}

void PointJoints::warmStart(StepArray<BodyState>& states) const {
    for (const PointJoint& p : m_joints) {
        BodyState a = states[size_t(p.a)], b = states[size_t(p.b)];
        const F3 rA = a.deltaRotation.rotate(p.armA), rB = b.deltaRotation.rotate(p.armB);
        const F3 turn = p.turns == TurnLock::acrossAxis ? p.angular.x * p.perpY + p.angular.y * p.perpZ
                      : p.turns == TurnLock::all       ? p.angular : F3{};
        push(a, b, p, p.linear, rA.cross(p.linear) + turn, rB.cross(p.linear) + turn);
        if (p.writeA) states[size_t(p.a)].v = a.v, states[size_t(p.a)].w = a.w;
        if (p.writeB) states[size_t(p.b)].v = b.v, states[size_t(p.b)].w = b.w;
    }
}

void PointJoints::solve(StepArray<BodyState>& states, const Step& step, bool useBias) {
    const auto made = Softness::make(std::min(step.jointHz, 0.25f * step.invH), step.jointDamping, step.h);
    const Soft s = useBias ? Soft{float(made.biasRate), float(made.massScale), float(made.impulseScale)} : Soft{0, 1, 0};
    for (PointJoint& p : m_joints) {
        BodyState a = states[size_t(p.a)], b = states[size_t(p.b)];
        Quat qa = product(a.deltaRotation, p.frameA);
        const Quat rel = relative(qa, product(b.deltaRotation, p.frameB));
        if (p.turns == TurnLock::acrossAxis) solveAcross(p, a, b, qa, rel, s);
        if (p.turns == TurnLock::all) solveAll(p, a, b, qa, rel, s);
        solvePoint(p, a, b, s);
        if (p.writeA) states[size_t(p.a)].v = a.v, states[size_t(p.a)].w = a.w;
        if (p.writeB) states[size_t(p.b)].v = b.v, states[size_t(p.b)].w = b.w;
    }
}

void PointJoints::store(std::vector<std::vector<Real>>& memory) const {
    for (const PointJoint& p : m_joints) {
        const Vector3 linear = real(p.linear), angular = real(p.angular);
        memory[p.index] = {linear.x, linear.y, linear.z, angular.x, angular.y, angular.z};
    }
}
} // namespace kp::boxstep
