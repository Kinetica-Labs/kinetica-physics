#pragma once
// Сдвиг позы тела за подшаг основного шага: из скорости получается сдвиг и поворот от позы начала кадра.
// Записан для T = float (одно тело) и T = FloatLane8 (восемь сразу), потому что решатель двигает тела
// пачками. Точный шаг двигает тела иначе — dynamics/Integrator.hpp (импульсы и позы Real).

#include "BodyState.hpp"
#include "math/FloatLanes.hpp"

namespace kp {

constexpr float kMaxLinearSpeed = 400.0f; // м/с, как b3WorldDef::maximumLinearSpeed у Box3D

// Произведение кватернионов a b.
template<class T> inline Rotation<T> product(Rotation<T> a, Rotation<T> b) {
    return {a.scalarPart * b.vectorPart + b.scalarPart * a.vectorPart + a.vectorPart.cross(b.vectorPart),
            a.scalarPart * b.scalarPart - a.vectorPart.dot(b.vectorPart)};
}

// Поза тела сейчас: start — в начале кадра, поворот с тех пор — в state.
inline Rotation<float> orientationNow(const BodyState& state, const Quaternion& start) {
    return product(state.deltaRotation, toFloat(start));
}

// q / |q|; у нулевого кватерниона — ноль.
template<class T> inline Rotation<T> normalized(Rotation<T> q) {
    const T inverseLength = inversePositive(squareRoot(q.scalarPart * q.scalarPart + q.vectorPart.dot(q.vectorPart)));
    return {inverseLength * q.vectorPart, inverseLength * q.scalarPart};
}

// Скорость длиннее limit укорачивается до limit; возвращает, было ли так хоть у одной полосы.
template<class T> inline bool capSpeed(LaneVector<T>& velocity, float limit) {
    const T squared = velocity.dot(velocity);
    const auto over = squared > splat<T>(limit * limit);
    if (!anyLane(over)) return false;
    // У медленных полос вместо квадрата длины берётся единица, чтобы не делить на ноль: скорость не меняется.
    const T scale = splat<T>(limit) / squareRoot(select(over, squared, splat<T>(1)));
    velocity = {select(over, scale * velocity.x, velocity.x), select(over, scale * velocity.y, velocity.y),
                select(over, scale * velocity.z, velocity.z)};
    return true;
}

// Уход конца плеча arm за подшаг h сверх скорости spin × arm, м/с: (R − 1) r / h − ω × r. R — поворот, который делает
// advancePose (Кэли): R r = r + (h ω×r + ½ h² ω×(ω×r)) / (1 + ¼ h² ω²).
inline Float3 turnDrift(Float3 spin, Float3 arm, float h) {
    const Float3 along = spin.cross(arm);
    const Float3 across = spin.cross(along);
    const float quarter = 0.25f * h * h * spin.dot(spin);
    return (1.0f / (1.0f + quarter)) * (0.5f * h * across - quarter * along);
}

// За подшаг h, с: deltaPosition += h v, deltaRotation += h (0, ω) deltaRotation / 2 с нормировкой. Скорости v
// и ω сначала ограничиваются пределами (kMaxLinearSpeed, м/с, и maxSpin, рад/с); возвращает, было ли так.
template<class T> inline bool advancePose(LaneBodyState<T>& state, float h, float maxSpin) {
    const bool linearCapped = capSpeed(state.linearVelocity, kMaxLinearSpeed);
    const bool angularCapped = capSpeed(state.angularVelocity, maxSpin);
    state.deltaPosition = state.deltaPosition + splat<T>(h) * state.linearVelocity;
    const auto rotationChange = product<T>({splat<T>(0.5f * h) * state.angularVelocity, T{}}, state.deltaRotation);
    state.deltaRotation = normalized<T>({state.deltaRotation.vectorPart + rotationChange.vectorPart,
                                         state.deltaRotation.scalarPart + rotationChange.scalarPart});
    return linearCapped || angularCapped;
}

} // namespace kp
