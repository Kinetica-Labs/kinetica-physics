#pragma once
// Сдвиг позы тела за подшаг. T — float для одного тела или FloatLane8 для восьми сразу.

#include "BodyState.h"
#include "../lanes/ContactMath.h"

namespace kp::boxstep {

constexpr float kMaxLinearSpeed = 400.0f; // м/с, как b3WorldDef::maximumLinearSpeed у Box3D

template<class T> inline Rotation<T> product(Rotation<T> a, Rotation<T> b)
{
    return {a.w * b.v + b.w * a.v + a.v.cross(b.v), a.w * b.w - a.v.dot(b.v)};
}

template<class T> inline Rotation<T> normalized(Rotation<T> q)
{
    const T inverseLength = inversePositive(squareRoot(q.w * q.w + q.v.dot(q.v)));
    return {inverseLength * q.v, inverseLength * q.w};
}

// Скорость длиннее limit укорачивается до limit; возвращает, было ли так хоть у одной полосы.
template<class T> inline bool capSpeed(Vec<T>& velocity, float limit)
{
    const T squared = velocity.dot(velocity);
    const auto over = squared > splat<T>(limit * limit);
    if (!anyLane(over)) return false;
    // Единица вместо длины у медленных полос — чтобы не делить на ноль; их скорость не меняется.
    const T scale = splat<T>(limit) / squareRoot(choose(over, squared, splat<T>(1)));
    velocity = {choose(over, scale * velocity.x, velocity.x), choose(over, scale * velocity.y, velocity.y),
                choose(over, scale * velocity.z, velocity.z)};
    return true;
}

// За подшаг h, с: позиция += h v, поворот q += h (0, ω) q / 2 с нормировкой.
// Возвращает, ограничивались ли скорости пределами (м/с и рад/с).
template<class T> inline bool advancePose(State<T>& state, float h, float maxSpin)
{
    const bool linearCapped = capSpeed(state.v, kMaxLinearSpeed);
    const bool angularCapped = capSpeed(state.w, maxSpin);
    state.deltaPosition = state.deltaPosition + splat<T>(h) * state.v;
    const auto change = product<T>({splat<T>(0.5f * h) * state.w, T{}}, state.deltaRotation);
    state.deltaRotation = normalized<T>({state.deltaRotation.v + change.v, state.deltaRotation.w + change.w});
    return linearCapped || angularCapped;
}

} // namespace kp::boxstep
