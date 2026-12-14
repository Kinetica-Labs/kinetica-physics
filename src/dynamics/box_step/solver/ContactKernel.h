#pragma once
// Формулы касания для одной площадки (T = float) и восьми сразу (T = FloatLane8), как contact_solver_wide.inl у Box3D:
// тёплый старт, толчок с поправкой глубины, расслабление без неё, отскок. Импульсы λ — Н·с, скорости — м/с и рад/с.

#include "ContactConstraint.h"
#include "../lanes/ContactMath.h"

// Состояние восьми тел должно оставаться в регистрах между вычислением и записью импульса.
#if defined(__GNUC__) || defined(__clang__)
#define KP_CONTACT_INLINE __attribute__((always_inline)) inline
#elif defined(_MSC_VER)
#define KP_CONTACT_INLINE __forceinline
#else
#define KP_CONTACT_INLINE inline
#endif

namespace kp::boxstep {

// Импульсы прошлого кадра прикладываются сразу, как b3WarmStartContactsW: решатель начинает с них, а не с нуля.
template<class T>
KP_CONTACT_INLINE void warmStart(const Patch<T>& patch, Load<T>& load, State<T>& a, State<T>& b, int count)
{
    T sum{};
    Vec<T> armA{}, armB{};
    for (int i = 0; i < count; ++i) {
        sum += load.normal[i];
        armA = armA + load.normal[i] * patch.points[i].a, armB = armB + load.normal[i] * patch.points[i].b;
    }
    const auto tangent = load.tangent1 * patch.t1 + load.tangent2 * patch.t2;
    const auto linear = tangent + sum * patch.normal, torque = load.twist * patch.normal + load.rolling;
    a.v = a.v - patch.invMassA * linear, b.v = b.v + patch.invMassB * linear;
    a.w = a.w - patch.inverseInertiaA.apply(armA.cross(patch.normal) + patch.centerA.cross(tangent) + torque);
    b.w = b.w + patch.inverseInertiaB.apply(armB.cross(patch.normal) + patch.centerB.cross(tangent) + torque);
}

// Зазор точки сейчас: зазор начала кадра плюс сдвиг тел вдоль нормали с тех пор (плечи неподвижны, как у Box3D).
template<class T> struct Placement {
    T distance;
    Vec<T> normalInA, normalInB;
    T gap(const Point<T>& point) const { return (distance + (normalInB.dot(point.b) - normalInA.dot(point.a))) + point.separation; }
};

template<class T>
KP_CONTACT_INLINE Placement<T> placement(const State<T>& a, const State<T>& b, Vec<T> normal)
{
    return {normal.dot(b.deltaPosition - a.deltaPosition), a.deltaRotation.inverse(normal), b.deltaRotation.inverse(normal)};
}

template<class T> struct Reaction {
    T change{}, load{}, lever{};  // прибавка нормального импульса, сам импульс, его момент — для трения и кручения
};

// Δλ = max(−mₙ (kᵥ vₙ + bias) − kλ λ, −λ), как b3PushContactsW (biased) и b3SolveContactsW. Над поверхностью (s > 0)
// поправка — s/h: касание ещё не наступило; в глубине — мягкость b3MakeSoft, не быстрее pushSpeed; глубже patch.firm —
// жёсткое касание с поправкой firmBias.
template<bool biased, class T>
KP_CONTACT_INLINE Reaction<T> solveNormals(const Patch<T>& patch, Load<T>& load, State<T>& a, State<T>& b, const Step& step, int count)
{
    const auto place = placement(a, b, patch.normal);
    const T invH = splat<T>(step.invH), zero{}, one = splat<T>(1.0f), limit = splat<T>(-step.pushSpeed);
    T forward = patch.normal.dot(b.v - a.v);
    Reaction<T> reaction;
    for (int i = 0; i < count; ++i) {
        const Point<T>& point = patch.points[i];
        const auto armA = point.a.cross(patch.normal), armB = point.b.cross(patch.normal);
        const T gap = place.gap(point), normalSpeed = forward + (armB.dot(b.w) - armA.dot(a.w));
        T force = point.mass * (normalSpeed + larger(zero, gap * invH));
        if constexpr (biased) {
            const auto apart = gap > zero;
            const auto deep = (patch.firm > zero) & (gap < zero - patch.firm);
            const T bias = choose(apart, gap * invH, choose(deep, larger(patch.firmBias * gap, limit), larger(patch.bias * gap, limit)));
            const T kv = choose(apart, one, choose(deep, one, patch.massScale)), kl = choose(apart, zero, choose(deep, zero, patch.impulseScale));
            force = point.mass * (kv * normalSpeed + bias) + kl * load.normal[i];
        }
        const T delta = larger(-force, -load.normal[i]);
        load.normal[i] += delta, reaction.change += delta;
        forward += (patch.invMassA + patch.invMassB) * delta;
        a.w = a.w - delta * point.responseA, b.w = b.w + delta * point.responseB;
        if constexpr (!biased) {
            load.total[i] += load.normal[i], reaction.load += load.normal[i], reaction.lever += point.lever * load.normal[i];
        }
    }
    return reaction;
}

// Сопротивление качению: момент не больше rolling · λ, как rollingResistance у Box3D.
template<class T>
KP_CONTACT_INLINE void solveRolling(const Patch<T>& patch, Load<T>& load, State<T>& a, State<T>& b, T normalLoad)
{
    const auto next = load.rolling + patch.rollingMass.apply(a.w - b.w);
    const T limit = patch.rolling * normalLoad, length2 = next.dot(next), eps = splat<T>(std::numeric_limits<float>::epsilon());
    const T scale = choose(length2 > limit * limit + eps, limit / (squareRoot(length2) + eps), splat<T>(1.0f));
    const auto change = scale * next - load.rolling;
    load.rolling = scale * next;
    a.w = a.w - patch.inverseInertiaA.apply(change), b.w = b.w + patch.inverseInertiaB.apply(change);
}

// Трение кручения вокруг нормали: момент не больше μ · Σ λᵢ rᵢ (twistMass у Box3D).
template<class T>
KP_CONTACT_INLINE void solveTwist(const Patch<T>& patch, Load<T>& load, State<T>& a, State<T>& b, T lever)
{
    const T limit = patch.friction * lever, impulse = -patch.twistMass * patch.normal.dot(b.w - a.w);
    const T delta = larger(-limit - load.twist, smaller(impulse, limit - load.twist));
    load.twist += delta;
    a.w = a.w - delta * patch.inverseInertiaA.apply(patch.normal), b.w = b.w + delta * patch.inverseInertiaB.apply(patch.normal);
}

// Трение площадки целиком в её центре: касательный импульс в круге радиуса μ · λ. Ответ — импульс для скоростей.
template<class T>
KP_CONTACT_INLINE Vec<T> solveFriction(const Patch<T>& patch, Load<T>& load, State<T>& a, State<T>& b, T normalLoad)
{
    const auto linear = b.v - a.v, angular = b.w.cross(patch.centerB) - a.w.cross(patch.centerA);
    const T v1 = patch.t1.dot(linear) + patch.t1.dot(angular), v2 = patch.t2.dot(linear) + patch.t2.dot(angular);
    const T next1 = load.tangent1 - (patch.tanXX * v1 + patch.tanXY * v2), next2 = load.tangent2 - (patch.tanXY * v1 + patch.tanYY * v2);
    const T limit = patch.friction * normalLoad, length2 = next1 * next1 + next2 * next2;
    const T scale = choose(length2 > limit * limit, limit / (squareRoot(length2) + splat<T>(std::numeric_limits<float>::epsilon())), splat<T>(1.0f));
    const auto impulse = (scale * next1 - load.tangent1) * patch.t1 + (scale * next2 - load.tangent2) * patch.t2;
    load.tangent1 = scale * next1, load.tangent2 = scale * next2;
    a.w = a.w - patch.inverseInertiaA.apply(patch.centerA.cross(impulse)), b.w = b.w + patch.inverseInertiaB.apply(patch.centerB.cross(impulse));
    return impulse;
}

// Нормали, затем (без поправки глубины) качение, кручение и трение; линейные скорости — одним импульсом в конце.
template<bool biased, class T>
KP_CONTACT_INLINE void solveContact(const Patch<T>& patch, Load<T>& load, State<T>& a, State<T>& b, const Step& step, int count)
{
    const auto reaction = solveNormals<biased>(patch, load, a, b, step, count);
    auto impulse = reaction.change * patch.normal;
    if constexpr (!biased) {
        if (step.rolling > 0) solveRolling(patch, load, a, b, reaction.load);
        solveTwist(patch, load, a, b, reaction.lever);
        impulse = solveFriction(patch, load, a, b, reaction.load) + impulse;
    }
    a.v = a.v - patch.invMassA * impulse, b.v = b.v + patch.invMassB * impulse;
}

// Отскок, как b3ApplyRestitutionW: скорость расхождения e · vₙ до удара, импульс не больше e · сжатия.
// Покоящийся или расходящийся контакт не создаёт отскока.
template<class T>
KP_CONTACT_INLINE void applyRestitution(const Patch<T>& patch, Load<T>& load, State<T>& a, State<T>& b, const Step& step, int count)
{
    const T zero{}, invH = splat<T>(step.invH), threshold = splat<T>(-step.bounceSpeed);
    const auto place = placement(a, b, patch.normal);
    for (int i = 0; i < count; ++i) {
        const Point<T>& point = patch.points[i];
        const T compression = load.total[i] - load.bounced[i];
        const auto armed = (patch.restitution > zero) & (point.approach < threshold) & (compression > zero);
        const T bias = choose(armed, patch.restitution * point.approach, larger(zero, place.gap(point) * invH));
        const T normalSpeed = patch.normal.dot((b.v + b.w.cross(point.b)) - (a.v + a.w.cross(point.a)));
        const T mass = choose(patch.restitution > zero, point.mass, zero);
        T impulse = larger(load.normal[i] - mass * (normalSpeed + bias), zero) - load.normal[i];
        const T approach = smaller(larger(-mass * normalSpeed, zero), larger(impulse, zero));
        const T allowance = patch.restitution * (compression + approach) - load.bounced[i];
        impulse = choose(armed, smaller(impulse, approach + larger(allowance, zero)), impulse);
        load.normal[i] += impulse, load.bounced[i] += impulse - approach, load.total[i] += impulse;
        const auto delta = impulse * patch.normal;
        a.w = a.w - impulse * point.responseA, b.w = b.w + impulse * point.responseB;
        a.v = a.v - patch.invMassA * delta, b.v = b.v + patch.invMassB * delta;
    }
}

template<Pass pass, class T>
KP_CONTACT_INLINE void kernel(const Patch<T>& patch, Load<T>& load, State<T>& a, State<T>& b, const Step& step, int count)
{
    if constexpr (pass == Pass::warm) warmStart(patch, load, a, b, count);
    if constexpr (pass == Pass::push) solveContact<true>(patch, load, a, b, step, count);
    if constexpr (pass == Pass::relax) solveContact<false>(patch, load, a, b, step, count);
    if constexpr (pass == Pass::bounce) applyRestitution(patch, load, a, b, step, count);
}

// Одна площадка вне пачек; скорости обратно — только телам с массой.
template<Pass pass>
KP_CONTACT_INLINE void scalarKernel(ScalarContactConstraint& contact, StepArray<BodyState>& states, const Step& step)
{
    auto a = states[contact.a], b = states[contact.b];
    kernel<pass>(contact.patch, contact.load, a, b, step, contact.count);
    if (contact.patch.invMassA > 0) states[contact.a].v = a.v, states[contact.a].w = a.w;
    if (contact.patch.invMassB > 0) states[contact.b].v = b.v, states[contact.b].w = b.w;
}

} // namespace kp::boxstep
