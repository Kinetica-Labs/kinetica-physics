#pragma once
// Тело в шаге M: состояние в подшаге, свойства на кадр и их путь — от Body в начале кадра обратно в Body в конце.

#include <dynamics/box_step/Lanes.h>
#include <dynamics/box_step/BoxStep.h>

#include <limits>
#include <type_traits>

namespace kp::boxstep {

// Тело в подшаге, как b3BodyState у Box3D: скорости v (м/с) и w (рад/с) и сдвиг от позы начала кадра — он меньше
// самой позы, и округление вдали от начала координат не растёт. Две загрузки AVX2: всё в одной строке кеша 64 байта.
template<class T> struct alignas(std::is_same_v<T,float> ? 64 : alignof(T)) State {
    Vec<T> v;
    T padV{};
    Vec<T> w;
    T padW{};
    Vec<T> deltaPosition;
    T padP{};
    Rotation<T> deltaRotation;
};
using BodyState = State<float>;

// Всё, что за кадр не меняется: масса, инерция в осях мира, прибавка скорости от сил за подшаг, затухание.
struct BodySolverData {
    Symmetric<float> inverseInertia;  // в осях мира, 1/(кг·м²)
    float invMass{}, dampV{};
    F3 dv, dw, principal;
    float dampW{};
    bool dynamic{}, moving{}, gyro{}, island{}; // island — тело решает задание острова, а не общий подшаг
    bool flight{}; // ни касаний, ни сочленений в кадре: положение по параболе, а не по скорости конца подшага
    bool fastRotation{}; // Body::allowFastRotation: предела поворота за кадр нет
};

// Предел угловой скорости тела, рад/с: maxSpin шага или никакого (b3_allowFastRotation у Box3D).
inline float spinLimit(const BodySolverData& data, float maxSpin) { return data.fastRotation ? std::numeric_limits<float>::infinity() : maxSpin; }

// Motion.cpp
BodySolverData properties(const Body& b, Vector3 gravity, float h);
void integrateVelocity(BodyState& state, const BodySolverData& data, const Body& body, float h);
void integratePosition(BodyState& state, float h, float maxSpin);
void restrictMotion(BodyState& state, float fraction, F3 gravityDt);
void publish(Body& body, const BodyState& state);

} // namespace kp::boxstep
