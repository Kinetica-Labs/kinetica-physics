#pragma once
// Формулы касания для одной площадки (T = float) и восьми сразу (T = FloatLane8), как contact_solver_wide.inl у Box3D:
// тёплый старт, толчок и сдвиг из глубины, расслабление, отскок. Импульсы λ — Н·с, скорости — м/с и рад/с.

#include "ContactConstraint.h"
#include "../body/PoseIntegration.h"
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

// Зазоры точек сейчас, м: зазор начала кадра плюс сдвиг тел вдоль нормали с тех пор (плечи неподвижны, как у Box3D).
template<class T> using Gaps = std::array<T, 4>;
template<class T>
KP_CONTACT_INLINE Gaps<T> gapsOf(const Patch<T>& patch, const State<T>& a, const State<T>& b, int count)
{
    const T distance = patch.normal.dot(b.deltaPosition - a.deltaPosition);
    const auto normalInA = a.deltaRotation.inverse(patch.normal), normalInB = b.deltaRotation.inverse(patch.normal);
    Gaps<T> gaps{};
    for (int i = 0; i < count; ++i) gaps[i] = (distance + (normalInB.dot(patch.points[i].b) - normalInA.dot(patch.points[i].a))) + patch.points[i].separation;
    return gaps;
}

template<class T> struct Reaction {
    T change{}, load{}, lever{};  // прибавка нормального импульса, сам импульс, его момент — для трения и кручения
};

// Импульсы всех точек площадки — одним шагом от одних и тех же скоростей: Δλ = t d, где d — ответ каждой точки самой по себе, не меньше −λ,
// а t — точный минимум цели вдоль d. Точки по очереди, как у Box3D, наклоняют ровно упавший куб: вторая уже видит толчок первой. Здесь
// порядка нет, и столбик не кренится. Точка вправе сблизиться за подшаг на свой зазор, но расходиться не обязана и в глубине: скорость,
// которой велено расходиться, берёт энергию из ниоткуда (proofs/lean, energy_never_grows_iff).
template<bool relax, class T>
KP_CONTACT_INLINE Reaction<T> solveNormals(const Patch<T>& patch, Load<T>& load, State<T>& a, State<T>& b, const Gaps<T>& gaps, const Step& step, int count)
{
    const auto turnA = patch.normal.cross(a.w), turnB = patch.normal.cross(b.w);
    const T zero{}, one = splat<T>(1.0f), invH = splat<T>(step.invH), forward = patch.normal.dot(b.v - a.v);
    std::array<T, 4> wanted;
    T down{}, push{}, held{};
    Vec<T> armA{}, armB{};
    for (int i = 0; i < count; ++i) {
        const Point<T>& point = patch.points[i];
        const T speed = forward + (turnB.dot(point.b) - turnA.dot(point.a)) + larger(zero, gaps[i] * invH), d = larger(-point.mass * speed, -load.normal[i]);
        wanted[i] = d, down += d * speed, push += d, held += load.normal[i];
        armA = armA + d * point.a, armB = armB + d * point.b;
    }
    const auto torqueA = armA.cross(patch.normal), torqueB = armB.cross(patch.normal);
    const auto spinA = patch.inverseInertiaA.apply(torqueA), spinB = patch.inverseInertiaB.apply(torqueB);
    T part = -down * inversePositive((patch.invMassA + patch.invMassB) * push * push + (torqueA.dot(spinA) + torqueB.dot(spinB))), least{};
    for (int i = 0; i < count; ++i) least = smaller(least, load.normal[i] + part * wanted[i]);
    part = choose(least < zero, smaller(part, one), part); // дальше единицы какой-то импульс стал бы отрицательным
    if constexpr (relax) part = choose(held > zero, part, zero); // без импульса расслаблять нечего: ответ не зависит от соседей по пачке
    Reaction<T> reaction;
    for (int i = 0; i < count; ++i) {
        load.normal[i] = larger(load.normal[i] + part * wanted[i], zero);
        if constexpr (relax) {
            load.total[i] += load.normal[i], reaction.load += load.normal[i], reaction.lever += patch.points[i].lever * load.normal[i];
        }
    }
    reaction.change = part * push;
    a.w = a.w - part * spinA, b.w = b.w + part * spinB;
    return reaction;
}

// Поворот на малый вектор turn, рад: q += (0, turn) q / 2 с нормировкой, как advancePose.
template<class T>
KP_CONTACT_INLINE void turnBy(State<T>& state, Vec<T> turn)
{
    const auto change = product<T>({splat<T>(0.5f) * turn, T{}}, state.deltaRotation);
    state.deltaRotation = normalized<T>({state.deltaRotation.v + change.v, state.deltaRotation.w + change.w});
}

// Точки глубже kRestDepth идут к поверхности сдвигом поз: скорость тел прежняя, и энергии не прибавляется. Все — одним шагом, как импульсы в
// solveNormals. Предел pushSpeed уменьшает весь сдвиг: обрезанный у каждой точки, он терял наклон, и столбик выбрасывало вбок. Ответ —
// полосы, где тела сдвинуты.
template<class T>
KP_CONTACT_INLINE unsigned partBodies(const Patch<T>& patch, State<T>& a, State<T>& b, const Gaps<T>& gaps, const Step& step, int count)
{
    const T zero{}, rest = splat<T>(float(kRestDepth)), most = splat<T>(step.pushSpeed * step.h);
    T down{}, push{}, deepest{};
    Vec<T> armA{}, armB{};
    for (int i = 0; i < count; ++i) {
        const T way = larger(-gaps[i] - rest, zero), d = patch.points[i].mass * way;
        deepest = larger(deepest, way), down += d * way, push += d, armA = armA + d * patch.points[i].a, armB = armB + d * patch.points[i].b;
    }
    const unsigned parted = lanesOf(push > zero);
    if (!parted) return 0;
    const auto torqueA = armA.cross(patch.normal), torqueB = armB.cross(patch.normal);
    const auto spinA = patch.inverseInertiaA.apply(torqueA), spinB = patch.inverseInertiaB.apply(torqueB);
    const T limit = smaller(splat<T>(1.0f), most * inversePositive(deepest));
    const T part = limit * down * inversePositive((patch.invMassA + patch.invMassB) * push * push + (torqueA.dot(spinA) + torqueB.dot(spinB)));
    a.deltaPosition = a.deltaPosition - (patch.invMassA * part * push) * patch.normal, turnBy(a, -part * spinA);
    b.deltaPosition = b.deltaPosition + (patch.invMassB * part * push) * patch.normal, turnBy(b, part * spinB);
    return parted;
}

// Сопротивление качению: момент не больше rolling · λ, как rollingResistance у Box3D.
template<class T>
KP_CONTACT_INLINE void solveRolling(const Patch<T>& patch, Load<T>& load, State<T>& a, State<T>& b, float rolling, T normalLoad)
{
    const auto next = load.rolling + patch.rollingMass.apply(a.w - b.w);
    const T limit = splat<T>(rolling) * normalLoad, length2 = next.dot(next);
    const T scale = choose(length2 > limit * limit, limit / squareRoot(length2), splat<T>(1.0f));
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
// Центр идёт за телами внутри кадра: сдвиг пары с начала кадра делится обратно массам, за ведомым или неподвижным телом — целиком
// за подвижным. Берётся он на середине подшага: скорость опоры тогда — хорда её дуги, а не касательная в начале, и вращающийся стол не
// сносит тело с окружности.
template<class T>
KP_CONTACT_INLINE Vec<T> solveFriction(const Patch<T>& patch, Load<T>& load, State<T>& a, State<T>& b, T normalLoad, float h)
{
    const auto linear = b.v - a.v, apart = b.deltaPosition - a.deltaPosition + splat<T>(0.5f * h) * linear;
    const T share = patch.invMassA / larger(patch.invMassA + patch.invMassB, splat<T>(std::numeric_limits<float>::min()));
    const auto centerA = patch.centerA + (splat<T>(1.0f) - share) * apart, centerB = patch.centerB - share * apart;
    const auto angular = b.w.cross(centerB) - a.w.cross(centerA);
    const T v1 = patch.t1.dot(linear) + patch.t1.dot(angular), v2 = patch.t2.dot(linear) + patch.t2.dot(angular);
    const T next1 = load.tangent1 - (patch.tanXX * v1 + patch.tanXY * v2), next2 = load.tangent2 - (patch.tanXY * v1 + patch.tanYY * v2);
    const T limit = patch.friction * normalLoad, length2 = next1 * next1 + next2 * next2;
    const T scale = choose(length2 > limit * limit, limit / squareRoot(length2), splat<T>(1.0f));
    const auto impulse = (scale * next1 - load.tangent1) * patch.t1 + (scale * next2 - load.tangent2) * patch.t2;
    load.tangent1 = scale * next1, load.tangent2 = scale * next2;
    a.w = a.w - patch.inverseInertiaA.apply(centerA.cross(impulse)), b.w = b.w + patch.inverseInertiaB.apply(centerB.cross(impulse));
    return impulse;
}

// Толчок: нормали, затем глубина — сдвигом поз. Расслабление: нормали ещё раз, качение, кручение и трение. Линейные скорости — одним
// импульсом в конце. Ответ — полосы, где сдвинуты позы.
template<bool relax, class T>
KP_CONTACT_INLINE unsigned solveContact(const Patch<T>& patch, Load<T>& load, State<T>& a, State<T>& b, const Step& step, int count)
{
    const auto gaps = gapsOf(patch, a, b, count);
    const auto reaction = solveNormals<relax>(patch, load, a, b, gaps, step, count);
    auto impulse = reaction.change * patch.normal;
    if constexpr (relax) {
        if (step.rolling > 0) solveRolling(patch, load, a, b, step.rolling, reaction.load);
        solveTwist(patch, load, a, b, reaction.lever);
        impulse = solveFriction(patch, load, a, b, reaction.load, step.h) + impulse;
    }
    a.v = a.v - patch.invMassA * impulse, b.v = b.v + patch.invMassB * impulse;
    if constexpr (relax) return 0;
    else return partBodies(patch, a, b, gaps, step, count);
}

// Отскок, как b3ApplyRestitutionW: скорость расхождения e · vₙ до удара, импульс не больше e · сжатия.
// Покоящийся или расходящийся контакт не создаёт отскока.
template<class T>
KP_CONTACT_INLINE void applyRestitution(const Patch<T>& patch, Load<T>& load, State<T>& a, State<T>& b, const Step& step, int count)
{
    const T zero{}, invH = splat<T>(step.invH), threshold = splat<T>(-step.bounceSpeed);
    const auto gaps = gapsOf(patch, a, b, count);
    for (int i = 0; i < count; ++i) {
        const Point<T>& point = patch.points[i];
        const T compression = load.total[i] - load.bounced[i];
        const auto armed = (patch.restitution > zero) & (point.approach < threshold) & (compression > zero);
        const T bias = choose(armed, patch.restitution * point.approach, larger(zero, gaps[i] * invH));
        const T normalSpeed = patch.normal.dot((b.v + b.w.cross(point.b)) - (a.v + a.w.cross(point.a)));
        const T mass = choose(patch.restitution > zero, point.mass, zero);
        T impulse = larger(load.normal[i] - mass * (normalSpeed + bias), zero) - load.normal[i];
        const T approach = smaller(larger(-mass * normalSpeed, zero), larger(impulse, zero));
        const T allowance = patch.restitution * (compression + approach) - load.bounced[i];
        impulse = choose(armed, smaller(impulse, approach + larger(allowance, zero)), impulse);
        load.normal[i] += impulse, load.bounced[i] += impulse - approach, load.total[i] += impulse;
        const auto delta = impulse * patch.normal;
        a.w = a.w - impulse * patch.inverseInertiaA.apply(point.a.cross(patch.normal)), b.w = b.w + impulse * patch.inverseInertiaB.apply(point.b.cross(patch.normal));
        a.v = a.v - patch.invMassA * delta, b.v = b.v + patch.invMassB * delta;
    }
}

// Ответ — полосы, где сдвинуты позы.
template<Pass pass, class T>
KP_CONTACT_INLINE unsigned kernel(const Patch<T>& patch, Load<T>& load, State<T>& a, State<T>& b, const Step& step, int count)
{
    if constexpr (pass == Pass::warm) warmStart(patch, load, a, b, count);
    if constexpr (pass == Pass::push) return solveContact<false>(patch, load, a, b, step, count);
    if constexpr (pass == Pass::relax) solveContact<true>(patch, load, a, b, step, count);
    if constexpr (pass == Pass::bounce) applyRestitution(patch, load, a, b, step, count);
    return 0;
}

// Одна площадка вне пачек; состояние обратно — только телам с массой.
template<Pass pass>
KP_CONTACT_INLINE void scalarKernel(ScalarContactConstraint& contact, StepArray<BodyState>& states, const Step& step)
{
    auto a = states[contact.a], b = states[contact.b];
    kernel<pass>(contact.patch, contact.load, a, b, step, contact.count);
    if (contact.patch.invMassA > 0) states[contact.a] = a;
    if (contact.patch.invMassB > 0) states[contact.b] = b;
}

} // namespace kp::boxstep
