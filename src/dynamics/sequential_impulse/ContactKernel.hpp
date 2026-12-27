#pragma once
// Формулы проходов по касаниям: что каждый проход делает с одной площадкой. Проходы (sequential_impulse/)
// обходят касания по очереди и решают каждое само по себе, как contact_solver_wide.inl у Box3D. Точный
// решатель островов (cone_solver/) и решатель точного шага (exact/ContactSolver) решают опору и трение
// вместе, другими формулами.
//
// Площадка — до четырёх точек с нормалью n (от тела a к b) и касательными t1, t2. Проход обрезает накопленные
// импульсы λ, Н·с, пределами:
//   нормаль   λᵢ ≥ 0                    опора не тянет
//   трение    (1 + t²)(1 + τ²) ≤ 2      t = |(λt1, λt2)| / μ Σ λᵢ, τ = |λtwist| / μ Σ λᵢ ℓᵢ,
//                                       ℓᵢ — расстояние точки до центра площадки
//   качение   |λrolling| ≤ ρ Σ λᵢ       ρ — rollingResistance
// Трение и качение обрезаются в проходе Relax по нормальным импульсам, только что найденным.
// Телу a импульс прилагается со знаком минус, телу b — со знаком плюс.
//
// Каждая формула написана один раз: для одной площадки (T = float) и для восьми сразу (T = FloatLane8, по
// площадке в полосе). Читать удобнее с runPass в конце файла: он показывает, что делает каждый проход.

#include "ContactConstraint.hpp"
#include "SubstepSettings.hpp"
#include "body/PoseIntegration.hpp"
#include "math/FloatLanes.hpp"
#include "math/ForceInline.hpp" // состояния восьми тел остаются в регистрах от чтения до записи

namespace kp {

// Сумма прибавок dᵢ нормального импульса по точкам и сумма Σ dᵢ rᵢ, где rᵢ — плечо точки. Первая меняет
// линейные скорости тел, вторая — угловые.
template<class T> struct ImpulseSum {
    T total{};
    LaneVector<T> weightedArmA{}, weightedArmB{};

    KP_FORCE_INLINE void add(T change, const ConstraintPoint<T>& point) {
        total += change;
        weightedArmA = weightedArmA + change * point.armA;
        weightedArmB = weightedArmB + change * point.armB;
    }
};

// Тёплый старт, как b3WarmStartContactsW: накопленные импульсы сразу прикладываются к телам, и решение
// начинается с них, а не с нуля. Нормальные действуют в своих точках, касательные — в центре площадки.
template<class T> KP_FORCE_INLINE void warmStart(const Patch<T>& patch, ContactImpulses<T>& impulses,
                                                 LaneBodyState<T>& a, LaneBodyState<T>& b, int count) {
    ImpulseSum<T> normal;
    for (int i = 0; i < count; ++i) normal.add(impulses.normal[i], patch.points[i]);
    const auto tangentImpulse = impulses.tangent1 * patch.tangent1 + impulses.tangent2 * patch.tangent2;
    const auto linearImpulse = tangentImpulse + normal.total * patch.normal;
    const auto torqueImpulse = impulses.twist * patch.normal + impulses.rolling;
    a.linearVelocity = a.linearVelocity - patch.inverseMassA * linearImpulse;
    b.linearVelocity = b.linearVelocity + patch.inverseMassB * linearImpulse;
    a.angularVelocity = a.angularVelocity -
                        patch.inverseInertiaA.apply(normal.weightedArmA.cross(patch.normal) +
                                                    patch.centerArmA.cross(tangentImpulse) + torqueImpulse);
    b.angularVelocity = b.angularVelocity +
                        patch.inverseInertiaB.apply(normal.weightedArmB.cross(patch.normal) +
                                                    patch.centerArmB.cross(tangentImpulse) + torqueImpulse);
}

// Зазоры точек сейчас, м: зазор начала кадра плюс сдвиг тел вдоль нормали с тех пор. Плечи в формулах
// остаются прежними, а поворот тела учитывается поворотом нормали в его осях.
template<class T> using Separations = std::array<T, 4>;
template<class T> KP_FORCE_INLINE Separations<T> separationsOf(const Patch<T>& patch, const LaneBodyState<T>& a,
                                                               const LaneBodyState<T>& b, int count) {
    const T shiftAlongNormal = patch.normal.dot(b.deltaPosition - a.deltaPosition);
    const auto normalInA = a.deltaRotation.rotateInverse(patch.normal);
    const auto normalInB = b.deltaRotation.rotateInverse(patch.normal);
    Separations<T> separations{};
    for (int i = 0; i < count; ++i) {
        const T armShift = normalInB.dot(patch.points[i].armB) - normalInA.dot(patch.points[i].armA);
        separations[i] = (shiftAlongNormal + armShift) + patch.points[i].separation;
    }
    return separations;
}

// Итог решения нормалей, нужный остальным проходам площадки.
template<class T> struct NormalResult {
    T change{}; // прибавка к сумме нормальных импульсов: ею меняются линейные скорости
    T total{};  // Σ λᵢ после прохода: от неё зависят пределы трения и качения
    T moment{}; // Σ λᵢ ℓᵢ после прохода: от него зависит предел кручения
};

// Ответ каждой точки, будь она на площадке одна: прибавка dᵢ к нормальному импульсу, которая гасит скорость
// sᵢ, но не уводит накопленный λᵢ ниже нуля:
//   dᵢ = max(−mᵢ sᵢ, −λᵢ),   sᵢ = vₙᵢ + max(0, зазорᵢ / h)
// Здесь mᵢ — нормальная масса точки, vₙᵢ — её скорость вдоль нормали (меньше нуля — точка сближается). Точка
// вправе сблизиться за подшаг на свой зазор, но расходиться не обязана.
//
// Ответы dᵢ лежат отдельно от сумм по ним: рядом с массивом компилятор держал бы и суммы в памяти, а не в
// регистрах.
template<class T> using PointAnswers = std::array<T, 4>; // dᵢ
template<class T> struct AnswerSums {
    ImpulseSum<T> impulses;
    T slope{};      // Σ dᵢ sᵢ: наклон цели вдоль d
    T heldBefore{}; // Σ λᵢ до прохода
};

template<class T> KP_FORCE_INLINE AnswerSums<T> answerPoints(const Patch<T>& patch, const ContactImpulses<T>& impulses,
                                                             const LaneBodyState<T>& a, const LaneBodyState<T>& b,
                                                             const Separations<T>& separations,
                                                             const SubstepSettings& step, int count,
                                                             PointAnswers<T>& answers) {
    const auto normalCrossSpinA = patch.normal.cross(a.angularVelocity);
    const auto normalCrossSpinB = patch.normal.cross(b.angularVelocity);
    const T zero{};
    const T inverseH = splat<T>(step.inverseH);
    const T linearSpeed = patch.normal.dot(b.linearVelocity - a.linearVelocity);
    AnswerSums<T> sums;
    for (int i = 0; i < count; ++i) {
        const ConstraintPoint<T>& point = patch.points[i];
        const T spinSpeed = normalCrossSpinB.dot(point.armB) - normalCrossSpinA.dot(point.armA);
        const T speed = linearSpeed + spinSpeed + larger(zero, separations[i] * inverseH);
        const T change = larger(-point.normalMass * speed, -impulses.normal[i]);
        answers[i] = change;
        sums.slope += change * speed;
        sums.impulses.add(change, point);
        sums.heldBefore += impulses.normal[i];
    }
    return sums;
}

// Что делает с телами общий шаг d всех точек площадки: повороты тел за единичную длину шага
//   spin = I⁻¹ Σ dᵢ (rᵢ × n)
// и кривизна цели вдоль d
//   dᵀK d = (mA⁻¹ + mB⁻¹) (Σ dᵢ)² + (Σ dᵢ rAᵢ × n)·spinA + (Σ dᵢ rBᵢ × n)·spinB.
template<class T> struct PushEffect {
    LaneVector<T> spinA, spinB; // рад/с
    T stiffness;                // dᵀK d
};

template<class T> KP_FORCE_INLINE PushEffect<T> pushEffect(const Patch<T>& patch, const ImpulseSum<T>& sum) {
    const auto torqueA = sum.weightedArmA.cross(patch.normal);
    const auto torqueB = sum.weightedArmB.cross(patch.normal);
    const auto spinA = patch.inverseInertiaA.apply(torqueA);
    const auto spinB = patch.inverseInertiaB.apply(torqueB);
    const T stiffness = (patch.inverseMassA + patch.inverseMassB) * sum.total * sum.total +
                        (torqueA.dot(spinA) + torqueB.dot(spinB));
    return {spinA, spinB, stiffness};
}

// Нормальные импульсы всех точек одним шагом от одних и тех же скоростей: Δλ = t d, где d — ответы точек, а
// t — точный минимум цели вдоль d,
//   t = −Σ dᵢ sᵢ / dᵀK d,
// но не больше 1, если иначе какой-нибудь импульс ушёл бы ниже нуля.
// Точки по очереди, как у Box3D, наклоняли бы куб, упавший плашмя: вторая видела бы толчок первой. Здесь
// порядка нет, и столбик не кренится. Расхождения решатель не требует даже у глубоко вошедшей точки: оно
// прибавляло бы энергию; глубину убирает сдвиг поз.
template<bool relax, class T>
KP_FORCE_INLINE NormalResult<T> solveNormals(const Patch<T>& patch, ContactImpulses<T>& impulses, LaneBodyState<T>& a,
                                             LaneBodyState<T>& b, const Separations<T>& separations,
                                             const SubstepSettings& step, int count) {
    PointAnswers<T> answers;
    const AnswerSums<T> sums = answerPoints(patch, impulses, a, b, separations, step, count, answers);
    const PushEffect<T> effect = pushEffect(patch, sums.impulses);
    const T zero{};
    T stepSize = -sums.slope * inversePositive(effect.stiffness);
    T lowest{};
    for (int i = 0; i < count; ++i) lowest = smaller(lowest, impulses.normal[i] + stepSize * answers[i]);
    stepSize = select(lowest < zero, smaller(stepSize, splat<T>(1.0f)), stepSize);
    // В Relax касание без импульса не меняется: пачку без импульсов пропускают целиком (Packet::idle).
    if constexpr (relax) stepSize = select(sums.heldBefore > zero, stepSize, zero);

    NormalResult<T> result;
    for (int i = 0; i < count; ++i) {
        impulses.normal[i] = larger(impulses.normal[i] + stepSize * answers[i], zero);
        if constexpr (relax) {
            result.total += impulses.normal[i];
            result.moment += patch.points[i].distanceFromCenter * impulses.normal[i];
        }
    }
    result.change = stepSize * sums.impulses.total;
    a.angularVelocity = a.angularVelocity - stepSize * effect.spinA;
    b.angularVelocity = b.angularVelocity + stepSize * effect.spinB;
    return result;
}

// Поворот позы на малый вектор rotation, рад: q += (0, rotation) q / 2 с нормировкой, как в advancePose.
template<class T> KP_FORCE_INLINE void rotateBy(LaneBodyState<T>& state, LaneVector<T> rotation) {
    const auto change = product<T>({splat<T>(0.5f) * rotation, T{}}, state.deltaRotation);
    state.deltaRotation = normalized<T>(
        {state.deltaRotation.vectorPart + change.vectorPart, state.deltaRotation.scalarPart + change.scalarPart});
}

// Сдвиг поз: точки, вошедшие глубже kRestDepth, выходят к поверхности сдвигом тел, а не скоростью, поэтому
// энергия не растёт. Как в solveNormals, все точки идут одним шагом вдоль d,
//   dᵢ = mᵢ · excessᵢ,
// где excessᵢ — глубина сверх kRestDepth. За подшаг убирается не больше pushSpeed · h глубины: если
// глубочайшая точка требует больше, весь сдвиг уменьшается в одной доле, иначе площадка теряет наклон, и
// столбик выбрасывает вбок. Возвращает полосы, где тела сдвинуты.
template<class T> KP_FORCE_INLINE unsigned separatePoses(const Patch<T>& patch, LaneBodyState<T>& a,
                                                         LaneBodyState<T>& b, const Separations<T>& separations,
                                                         const SubstepSettings& step, int count) {
    const T zero{};
    const T restDepth = splat<T>(float(kRestDepth));
    const T mostShift = splat<T>(step.pushSpeed * step.h);
    ImpulseSum<T> sum;
    T weightedDepth{}, deepest{};
    for (int i = 0; i < count; ++i) {
        const T excess = larger(-separations[i] - restDepth, zero);
        const T change = patch.points[i].normalMass * excess;
        deepest = larger(deepest, excess);
        weightedDepth += change * excess;
        sum.add(change, patch.points[i]);
    }
    const unsigned moved = lanesOf(sum.total > zero);
    if (!moved) return 0;

    const PushEffect<T> effect = pushEffect(patch, sum);
    const T limit = smaller(splat<T>(1.0f), mostShift * inversePositive(deepest));
    const T stepSize = limit * weightedDepth * inversePositive(effect.stiffness);
    a.deltaPosition = a.deltaPosition - (patch.inverseMassA * stepSize * sum.total) * patch.normal;
    rotateBy(a, -stepSize * effect.spinA);
    b.deltaPosition = b.deltaPosition + (patch.inverseMassB * stepSize * sum.total) * patch.normal;
    rotateBy(b, stepSize * effect.spinB);
    return moved;
}

// Сопротивление качению, как rollingResistance у Box3D: накопленный момент сдвигается так, чтобы погасить
// относительное вращение тел, и обрезается шаром радиуса rolling · Σ λᵢ.
template<class T> KP_FORCE_INLINE void solveRolling(const Patch<T>& patch, ContactImpulses<T>& impulses,
                                                    LaneBodyState<T>& a, LaneBodyState<T>& b, float rolling,
                                                    T normalTotal) {
    const auto candidate = impulses.rolling + patch.rollingMass.apply(a.angularVelocity - b.angularVelocity);
    const T limit = splat<T>(rolling) * normalTotal;
    const T squaredLength = candidate.dot(candidate);
    const T scale = select(squaredLength > limit * limit, limit / squareRoot(squaredLength), splat<T>(1.0f));
    const auto change = scale * candidate - impulses.rolling;
    impulses.rolling = scale * candidate;
    a.angularVelocity = a.angularVelocity - patch.inverseInertiaA.apply(change);
    b.angularVelocity = b.angularVelocity + patch.inverseInertiaB.apply(change);
}

// Доля k, на которую надо умножить обе части трения, чтобы точка легла на поверхность предела (см. FrictionShare):
// корень уравнения a b k⁴ + (a + b) k² = 1.
template<class T> KP_FORCE_INLINE T shareOnLimit(T a, T b) {
    const T sum = a + b;
    return squareRoot(splat<T>(2.0f) * inversePositive(sum + squareRoot(sum * sum + splat<T>(4.0f) * (a * b))));
}

// Предел трения площадки. Сила t и момент τ, в долях своих наибольших μ Σ λᵢ и μ Σ λᵢ ℓᵢ, расходуют одно и то же
// трение точек: пока площадка крутится, на торможение остаётся меньше. Предел —
//   (1 + t²)(1 + τ²) ≤ 2:
// у точек на окружности он отличается от закона Кулона в каждой точке не больше чем на 1 %, у четырёх углов
// квадрата — на 2,3 %. Раздельные пределы t ≤ 1 и τ ≤ 1 держат крепче настоящего: диск, который и скользит, и
// крутится, теряет силу на глазах (Farkas, Bartels, Unger, Wolf, PRL 90, 248302, 2003).
template<class T> struct FrictionShare {
    T force, twist; // какую часть желаемых силы и момента площадка удержит
};

// Ближайшая к желаемым силе и моменту точка поверхности; a = t², b = τ² желаемых, a + b + a b > 1. Расстояние
// меряется энергией, twistWeight — вес силы против веса момента в нём:
//   t = √a / (1 + s (1 + τ²)),   τ = √b / (1 + s w (1 + t²)),   w = twistWeight.
// Множитель s находит один шаг Ньютона от догадки «обе части уменьшены в одной доле»; остаток убирает та же доля.
template<class T> KP_FORCE_INLINE FrictionShare<T> nearestOnLimit(T a, T b, T twistWeight) {
    const T zero{};
    const T one = splat<T>(1.0f);
    const T guess = shareOnLimit(a, b);
    T force = a * guess * guess;
    T twist = b * guess * guess;
    T slopeForce = one + twist;
    T slopeTwist = one + force;
    const T pull = a + b * inversePositive(twistWeight * twistWeight);
    const T length = force * slopeForce * slopeForce + twist * slopeTwist * slopeTwist;
    T multiplier = (one - guess) * squareRoot(pull * inversePositive(length));
    T shareForce = one / (one + multiplier * slopeForce);
    T shareTwist = one / (one + multiplier * twistWeight * slopeTwist);

    slopeForce = one + b * shareTwist * shareTwist;
    slopeTwist = one + a * shareForce * shareForce;
    shareForce = one / (one + multiplier * slopeForce);
    shareTwist = one / (one + multiplier * twistWeight * slopeTwist);
    force = a * shareForce * shareForce;
    twist = b * shareTwist * shareTwist;
    const T size = force + twist + force * twist;
    const T slope = force * slopeForce * (one + twist) * shareForce +
                    twist * twistWeight * slopeTwist * (one + force) * shareTwist;
    multiplier = larger(multiplier + (squareRoot(size) - one) * size * inversePositive(slope), zero);
    shareForce = one / (one + multiplier * slopeForce);
    shareTwist = one / (one + multiplier * twistWeight * slopeTwist);

    const T last = shareOnLimit(a * shareForce * shareForce, b * shareTwist * shareTwist);
    return {last * shareForce, last * shareTwist};
}

// Трение площадки в её центре: сила вдоль касательных (x, y) и момент вокруг нормали (z), одной тройкой.
// Пока площадка держит, хватает импульса, гасящего скольжение целиком, λ − K⁻¹ slip. Если он за пределом, площадка
// скользит. Тогда импульс меняется строго против скольжения, а не вдоль K⁻¹ slip, иначе вытянутое тело, скользящее
// наискосок, уходит вбок; затем берётся ближайшая точка предела.
template<class T> KP_FORCE_INLINE LaneVector<T> frictionImpulse(const Patch<T>& patch, LaneVector<T> held,
                                                                LaneVector<T> slip, const NormalResult<T>& normals) {
    constexpr float kLeastGrip = 1e-12f; // квадрат доли: удержать меньше миллионной части — не удержать ничего
    const T zero{};
    const T one = splat<T>(1.0f);
    const T mostForce = patch.friction * normals.total;
    const T mostTwist = patch.friction * normals.moment;
    const T forceSquared = mostForce * mostForce;
    const T twistSquared = mostTwist * mostTwist;
    const T inverseForce = inversePositive(forceSquared);
    const T inverseTwist = inversePositive(twistSquared);
    // Обнуляет часть, для которой предела нет, и возвращает квадраты долей желаемого импульса.
    const auto sharesOf = [&](LaneVector<T>& wanted) {
        const T force = wanted.x * wanted.x + wanted.y * wanted.y;
        const T twist = wanted.z * wanted.z;
        const auto grips = forceSquared > splat<T>(kLeastGrip) * force;
        const auto gripsTwist = twistSquared > splat<T>(kLeastGrip) * twist;
        wanted = {select(grips, wanted.x, zero), select(grips, wanted.y, zero), select(gripsTwist, wanted.z, zero)};
        return FrictionShare<T>{select(grips, force * inverseForce, zero),
                                select(gripsTwist, twist * inverseTwist, zero)};
    };

    LaneVector<T> stopping = held - patch.frictionMass.apply(slip);
    const FrictionShare<T> stop = sharesOf(stopping);
    const auto slides = stop.force + stop.twist + stop.force * stop.twist > one;
    if (!anyLane(slides)) return stopping;

    LaneVector<T> sliding = held - LaneVector<T>{patch.slidingMass * slip.x, patch.slidingMass * slip.y,
                                                 patch.twistMass * slip.z};
    const FrictionShare<T> wanted = sharesOf(sliding);
    const auto isOver = wanted.force + wanted.twist + wanted.force * wanted.twist > one;
    const T twistWeight = patch.twistMass * inversePositive(patch.slidingMass) * forceSquared * inverseTwist;
    const FrictionShare<T> nearest = nearestOnLimit(wanted.force, wanted.twist, twistWeight);
    const T shareForce = select(isOver, nearest.force, one);
    const T shareTwist = select(isOver, nearest.twist, one);
    return {select(slides, shareForce * sliding.x, stopping.x), select(slides, shareForce * sliding.y, stopping.y),
            select(slides, shareTwist * sliding.z, stopping.z)};
}

// Прикладывает трение площадки к угловым скоростям; прибавка к линейным возвращается, чтобы solveContact приложил
// её вместе с нормальной. Центр идёт за телами: смещение тела b относительно a делится обратно массам — центр
// следует за лёгким телом и целиком за подвижным, если второе неподвижно. Смещение берётся на середине подшага:
// скорость опоры тогда — хорда её дуги, а не касательная в начале, и вращающийся стол не сносит тело с окружности.
template<class T> KP_FORCE_INLINE LaneVector<T> solveFriction(const Patch<T>& patch, ContactImpulses<T>& impulses,
                                                              LaneBodyState<T>& a, LaneBodyState<T>& b,
                                                              const NormalResult<T>& normals, float h) {
    const auto relativeLinear = b.linearVelocity - a.linearVelocity;
    const auto relativeShift = b.deltaPosition - a.deltaPosition + splat<T>(0.5f * h) * relativeLinear;
    const T followA = patch.inverseMassA /
                      larger(patch.inverseMassA + patch.inverseMassB, splat<T>(std::numeric_limits<float>::min()));
    const auto centerA = patch.centerArmA + (splat<T>(1.0f) - followA) * relativeShift;
    const auto centerB = patch.centerArmB - followA * relativeShift;
    const auto velocity = relativeLinear + (b.angularVelocity.cross(centerB) - a.angularVelocity.cross(centerA));
    const LaneVector<T> slip{patch.tangent1.dot(velocity), patch.tangent2.dot(velocity),
                             patch.normal.dot(b.angularVelocity - a.angularVelocity)};

    const LaneVector<T> held{impulses.tangent1, impulses.tangent2, impulses.twist};
    const LaneVector<T> found = frictionImpulse(patch, held, slip, normals);
    const LaneVector<T> change = found - held;
    impulses.tangent1 = found.x;
    impulses.tangent2 = found.y;
    impulses.twist = found.z;
    const auto impulse = change.x * patch.tangent1 + change.y * patch.tangent2;
    const auto twist = change.z * patch.normal;
    a.angularVelocity = a.angularVelocity - patch.inverseInertiaA.apply(centerA.cross(impulse) + twist);
    b.angularVelocity = b.angularVelocity + patch.inverseInertiaB.apply(centerB.cross(impulse) + twist);
    return impulse;
}

// Проход PushOut (relax = false): нормали, затем сдвиг поз. Проход Relax (relax = true): нормали ещё раз,
// затем качение и трение. Линейные скорости меняются один раз в конце — суммой нормального и
// касательного импульсов. Возвращает полосы, где сдвинуты позы.
template<bool relax, class T> KP_FORCE_INLINE unsigned solveContact(const Patch<T>& patch, ContactImpulses<T>& impulses,
                                                                    LaneBodyState<T>& a, LaneBodyState<T>& b,
                                                                    const SubstepSettings& step, int count) {
    const auto separations = separationsOf(patch, a, b, count);
    const auto normals = solveNormals<relax>(patch, impulses, a, b, separations, step, count);
    auto impulse = normals.change * patch.normal;
    if constexpr (relax) {
        if (step.rollingResistance > 0) solveRolling(patch, impulses, a, b, step.rollingResistance, normals.total);
        impulse = solveFriction(patch, impulses, a, b, normals, step.h) + impulse;
    }
    a.linearVelocity = a.linearVelocity - patch.inverseMassA * impulse;
    b.linearVelocity = b.linearVelocity + patch.inverseMassB * impulse;
    if constexpr (relax)
        return 0;
    else
        return separatePoses(patch, a, b, separations, step, count);
}

// Один проход над одной площадкой или над восемью. WarmStart — warmStart, PushOut — solveContact<false>,
// Relax — solveContact<true>. Возвращает полосы, где сдвинуты позы (только у PushOut).
template<SolverPass pass, class T> KP_FORCE_INLINE unsigned runPass(const Patch<T>& patch, ContactImpulses<T>& impulses,
                                                                    LaneBodyState<T>& a, LaneBodyState<T>& b,
                                                                    const SubstepSettings& step, int count) {
    if constexpr (pass == SolverPass::WarmStart) warmStart(patch, impulses, a, b, count);
    if constexpr (pass == SolverPass::PushOut) return solveContact<false>(patch, impulses, a, b, step, count);
    if constexpr (pass == SolverPass::Relax) solveContact<true>(patch, impulses, a, b, step, count);
    return 0;
}

// На сколько пара ушла за подшаг от места, где найдена её площадка, м: сдвиг её точек друг относительно друга и
// поворот тел, отсчитанный на меньшем из двух плеч.
template<class T> KP_FORCE_INLINE T driftOf(const Patch<T>& patch, const LaneBodyState<T>& a, const LaneBodyState<T>& b,
                                            float h) {
    const auto slip = b.linearVelocity + b.angularVelocity.cross(patch.centerArmB) - a.linearVelocity -
                      a.angularVelocity.cross(patch.centerArmA);
    const auto turn = b.angularVelocity - a.angularVelocity;
    const T armSquared = smaller(patch.centerArmA.dot(patch.centerArmA), patch.centerArmB.dot(patch.centerArmB));
    return splat<T>(h) * (squareRoot(slip.dot(slip)) + squareRoot(turn.dot(turn) * armSquared));
}

// Одна площадка вне пачек: тела берутся из массива состояний, а записываются обратно только те, у которых
// есть масса.
template<SolverPass pass> KP_FORCE_INLINE void scalarKernel(ScalarContactConstraint& contact,
                                                            StepArray<BodyState>& states, const SubstepSettings& step) {
    auto a = states[contact.a];
    auto b = states[contact.b];
    runPass<pass>(contact.patch, contact.impulses, a, b, step, contact.pointCount);
    if constexpr (pass == SolverPass::PushOut) contact.drift += driftOf(contact.patch, a, b, step.h);
    if (contact.patch.inverseMassA > 0) states[contact.a] = a;
    if (contact.patch.inverseMassB > 0) states[contact.b] = b;
}

} // namespace kp
