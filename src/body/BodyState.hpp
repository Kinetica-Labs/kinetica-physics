#pragma once
// Тело в основном шаге на пути от Body в начале кадра обратно в Body в конце. За кадр меняется только
// состояние тела (BodyState): скорости и сдвиг от позы начала кадра. Остальное — масса, инерция, прибавки
// скорости от сил — весь кадр одно и то же и лежит в BodySolverData.

#include "body/Body.hpp"
#include "math/LaneVectors.hpp"

#include <type_traits>

namespace kp {

constexpr float kFastestSpin = 10000.0f; // рад/с, 95 тысяч оборотов в минуту: быстрее только турбины

// Тело в подшаге, как b3BodyState у Box3D: скорости и сдвиг от позы начала кадра. Сдвиг мал рядом с самой
// позой, поэтому округление вдали от начала координат не растёт. При T = float запись занимает 64 байта —
// одну строку кэша и две загрузки AVX2; pad* дополняют трёхмерные векторы до четырёх чисел.
template<class T> struct alignas(std::is_same_v<T, float> ? 64 : alignof(T)) LaneBodyState {
    LaneVector<T> linearVelocity; // м/с
    T linearVelocityPadding{};
    LaneVector<T> angularVelocity; // рад/с, оси мира
    T angularVelocityPadding{};
    LaneVector<T> deltaPosition; // м
    T deltaPositionPadding{};
    Rotation<T> deltaRotation; // поворот от начала кадра
};
using BodyState = LaneBodyState<float>;

inline Quaternion toQuaternion(const Rotation<float>& turn) {
    return {turn.scalarPart, turn.vectorPart.x, turn.vectorPart.y, turn.vectorPart.z};
}
// Поворот тела с начала кадра.
inline Quaternion turnOf(const BodyState& state) { return toQuaternion(state.deltaRotation); }

// Скорость точки тела с плечом arm от центра масс: v + ω × r.
inline Float3 pointVelocity(const BodyState& body, Float3 arm) {
    return body.linearVelocity + body.angularVelocity.cross(arm);
}
// Скорость точки тела b относительно точки тела a: вдоль нормали от a к b плюс — расходятся, минус — сближаются.
inline Float3 relativePointVelocity(const BodyState& a, Float3 armA, const BodyState& b, Float3 armB) {
    return pointVelocity(b, armB) - a.linearVelocity - a.angularVelocity.cross(armA);
}

// Всё, что за кадр не меняется. Порядок полей важен: решатель читает первые 32 байта — обратную инерцию, обратную
// массу и затухание — одной загрузкой (packBodies в WideContactSolver.cpp).
struct BodySolverData {
    Symmetric<float> inverseInertia; // в осях мира, 1/(кг·м²)
    float inverseMass{};
    float linearDampingFactor{}; // v ← v · linearDampingFactor за подшаг
    Float3 linearGain;           // прибавка скорости за подшаг от силы и тяжести, м/с
    Float3 angularGain;          // то же от момента, рад/с
    Float3 principalInertia;     // главные моменты инерции, кг·м²
    float angularDampingFactor{};
    bool isDynamic{};           // у тела есть масса
    bool isMovable{};           // тело с массой или заданной скоростью (isDriven)
    bool hasGyroscopicTorque{}; // нужен гироскопический момент: главные моменты заметно различаются
    bool isInConeIsland{};      // тело решает задание острова точным решателем, а не общий подшаг
    bool isFlying{};            // ни касаний, ни сочленений: положение по параболе, а не по скорости конца подшага
    bool isTouching{};          // в острове тела касания давят или сомкнутся за кадр: сочленения решаются с ними
    bool startsElsewhere{};     // ударенное тело летит с мнимого места: до удара его там не было (ElasticImpacts)
    bool fastRotation{};        // Body::allowFastRotation: предел вращения — kFastestSpin
};

// Предел угловой скорости тела, рад/с: maxSpin шага, а у тела с быстрым вращением — kFastestSpin.
inline float spinLimit(const BodySolverData& data, float maxSpin) { return data.fastRotation ? kFastestSpin : maxSpin; }

// Свойства тела на кадр. h — подшаг, с; функции ниже определены в BodyState.cpp.
BodySolverData makeSolverData(const Body& body, Vector3 gravity, float h);
// Меняет главные моменты инерции, кг·м², на этот кадр; orientation — поза тела.
void setPrincipalInertia(BodySolverData& data, Quaternion orientation, Float3 inertia);
// Прибавка скорости от сил и затухание за подшаг.
void integrateVelocity(BodyState& state, const BodySolverData& data, float h);
// Прибавка угловой скорости от гироскопического момента за время h, поза прежняя.
void applyGyroscopicTorque(BodyState& state, const BodySolverData& data, const Body& body, float h);

// Поворот тела за подшаг без внешних моментов: момент импульса и энергия прежние, а угловая скорость меняется вместе с
// осями тела. Повернуть тело надо со скоростью middle, рад/с; после поворота его угловая скорость — end.
struct FreeTurn {
    Float3 middle, end;
};
// orientation — поза в начале подшага. У тела с почти равными главными моментами middle и end равны spin.
FreeTurn freeTurn(Float3 spin, Rotation<float> orientation, const BodySolverData& data, float h);

// Свободный поворот, который идёт подшаг за подшагом. Помнит момент импульса: его меняют только толчки, а угловая
// скорость каждый раз находится из него и позы. Пересчёт из скорости терял бы на каждом подшаге долю вращения вокруг
// вертикали.
class GyroscopicTurn {
public:
    bool isTurning() const { return m_isTurning; }

    // Угловая скорость перед толчком, рад/с. Если тело после него поворачивается, это скорость середины подшага h, с
    // (FreeTurn::middle); перед последним толчком h = 0, и это скорость в самой позе.
    Vector3 start(Vector3 velocity, const Rotation<float>& orientation, const BodySolverData& data, float h);
    Vector3 startSpin() const { return m_startSpin; }

    // Толчок состоялся: impulse — момент, который он передал телу, Н·м·с.
    void finish(Vector3 impulse) { m_momentum += impulse; }

private:
    Vector3 m_momentum;  // кг·м²/с
    Vector3 m_startSpin; // рад/с: угловая скорость до толчка
    bool m_isTurning = false;
};

// Сдвиг и поворот за подшаг; скорости ограничены пределами (PoseIntegration.hpp).
void integratePose(BodyState& state, float h, float maxSpin);
// Укорачивает движение кадра до доли fraction (непрерывное столкновение остановило тело).
void restrictMotion(BodyState& state, const BodySolverData& data, const Body& body, float fraction, Float3 gravityDt);
// Итог кадра: поза, импульс и момент импульса тела.
void writeToBody(Body& body, const BodyState& state);

} // namespace kp
