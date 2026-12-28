// Свободный полёт. Центр масс идёт по прямой, а вращение сложнее: момент импульса L стоит на месте, но у
// несимметричного тела угловая скорость ω = I⁻¹ L меняется, пока оно поворачивается. Так кувыркается брошенная книга.
//
// Hairer, Lubich, Wanner, «Geometric Numerical Integration», главы II, IV и VII.

#include "Integrator.hpp"

namespace kp {
namespace {

// Как меняется exp(u) v, когда поворот u получает добавку δ: на J δ × (exp(u) v). Здесь J δ; ряды по |u| ≤ kMaxTurn /
// 2.
Vector3 rotationChange(Vector3 u, Vector3 delta) {
    const Real squared = u.dot(u);
    const Real a = Real(0.5) - squared / 24;    // (1 − cos|u|) / |u|²
    const Real b = Real(1) / 6 - squared / 120; // (|u| − sin|u|) / |u|³
    return delta + a * u.cross(delta) + b * u.cross(u.cross(delta));
}

// Поворот тела за время step, в его осях. Угловая скорость берётся в середине пути, и поворот θ входит в обе части:
//
//   θ = step · I⁻¹ exp(−θ/2) L
//
// Уравнение решает метод Ньютона. Простые итерации у длинного стержня расходятся: малый наклон меняет его угловую
// скорость в сотню раз сильнее себя самого.
Vector3 midpointTurn(Vector3 momentum, Vector3 inverseInertia, Real step) {
    constexpr int kIterations = 4;
    Vector3 turn = step * inverseInertia.scaled(momentum);

    for (int iteration = 0; iteration < kIterations; ++iteration) {
        const Vector3 half = Real(-0.5) * turn;
        const Vector3 middle = Quaternion::fromRotationVector(half).rotate(momentum);
        const Vector3 residual = turn - step * inverseInertia.scaled(middle);

        const auto derivativeAlong = [&](Vector3 axis) {
            return axis + (step / 2) * inverseInertia.scaled(rotationChange(half, axis).cross(middle));
        };
        turn -= solveColumns(derivativeAlong({1, 0, 0}), derivativeAlong({0, 1, 0}), derivativeAlong({0, 0, 1}),
                             residual);
    }
    return turn;
}

// Три шага средней точки, средний — назад во времени: их ошибки гасят друг друга, и точность вырастает со второго
// порядка до четвёртого (Yoshida, 1990).
void rotateFreely(Body& body, Real time) {
    constexpr Real kOuter = Real(1.3512071919596578); // 1 / (2 − ∛2)
    for (const Real weight : {kOuter, 1 - 2 * kOuter, kOuter}) {
        const Vector3 momentum = body.orientation.rotateInverse(body.angularMomentum);
        const Vector3 turn = midpointTurn(momentum, body.mass.inverseInertia, weight * time);
        body.orientation = (body.orientation * Quaternion::fromRotationVector(turn)).unit();
    }
}

// Метод Гаусса с тремя узлами: доли шага, веса и скорость в узле i по ускорениям узлов j.
struct GaussNodes {
    static constexpr Real kRoot = Real(3.872983346207417); // √15
    static constexpr Real kTime[3] = {Real(0.5) - kRoot / 10, Real(0.5), Real(0.5) + kRoot / 10};
    static constexpr Real kWeight[3] = {Real(5) / 18, Real(4) / 9, Real(5) / 18};
    static constexpr Real kReach[3][3] = {{Real(5) / 36, Real(2) / 9 - kRoot / 15, Real(5) / 36 - kRoot / 30},
                                          {Real(5) / 36 + kRoot / 24, Real(2) / 9, Real(5) / 36 - kRoot / 24},
                                          {Real(5) / 36 + kRoot / 30, Real(2) / 9 + kRoot / 15, Real(5) / 36}};
};

} // namespace

Vector3 slowedByAir(const Body& body, Vector3 velocity, Real time) {
    const Real slowing = body.mass.inverseMass * body.airDrag * velocity.length() * time;
    return (-slowing / (1 + slowing)) * velocity;
}

// Ищется только поправка воздуха к параболе. Её ускорение −k |v| v берётся в трёх узлах шага, а скорость в узлах сама
// зависит от этих ускорений — поэтому круги, пока ответ меняется. Каждый круг уменьшает ошибку примерно в 1 / (k |v| t)
// раз: у кубика в тысячи. Порядок метода шестой, и за 1/60 с ошибка мельче округления.
//
// Hairer, Lubich, Wanner, «Geometric Numerical Integration», глава II.1.
AirFlight flyThroughAir(const Body& body, Vector3 acceleration, Real time) {
    using Nodes = GaussNodes;
    constexpr int kMostRounds = 30;
    constexpr Real kStrongDrag = Real(0.25); // доля скорости, которую воздух отнимает за шаг: дальше круги расходятся

    const Vector3 start = body.linearVelocity();
    const Real drag = body.mass.inverseMass * body.airDrag; // k, 1/м
    const Real fastest = start.length() + acceleration.length() * time;
    if (drag * fastest * time > kStrongDrag) {
        // Пушинка: неявный шаг v₁ = v₀ + t a − k t |v₁| v₁, квадратное уравнение для |v₁|. Грубее, зато устойчиво, и
        // предельная скорость, при которой k v² = a, точна.
        const Vector3 pushed = start + time * acceleration;
        const Vector3 end = (2 / (1 + sqrt(1 + 4 * drag * time * pushed.length()))) * pushed;
        return {(time / 2) * (start + end), end - start};
    }

    Vector3 slowing[3]; // ускорение от воздуха в узлах, м/с²
    for (int round = 0; round < kMostRounds; ++round) {
        bool isSettled = true;
        for (int i = 0; i < 3; ++i) {
            const Vector3 lost = Nodes::kReach[i][0] * slowing[0] + Nodes::kReach[i][1] * slowing[1] +
                                 Nodes::kReach[i][2] * slowing[2];
            const Vector3 velocity = start + time * (Nodes::kTime[i] * acceleration + lost);
            const Vector3 found = (-drag * velocity.length()) * velocity;
            isSettled = isSettled && found == slowing[i];
            slowing[i] = found;
        }
        if (isSettled) break;
    }

    // Сдвиг — двойной интеграл: ускорение в миг t действует на оставшуюся часть шага, 1 − t.
    AirFlight flight{time * start + (time * time / 2) * acceleration, time * acceleration};
    for (int i = 0; i < 3; ++i) {
        const Vector3 gain = (time * Nodes::kWeight[i]) * slowing[i];
        flight.gain += gain;
        flight.shift += (time * (1 - Nodes::kTime[i])) * gain;
    }
    return flight;
}

void integratePose(Body& body, Real dt) {
    if (body.hasInfiniteMass()) return carryDriven(body, dt);
    body.position += dt * body.linearVelocity();

    const Vector3 inverse = body.mass.inverseInertia;
    const bool spinsSteadily = inverse.x == inverse.y && inverse.y == inverse.z; // шар, куб: ω постоянна

    // Быстрый поворот проходится частями. Длина части зависит только от тела в её начале, поэтому короткий полёт —
    // точное начало длинного: на это полагается поиск времени удара.
    for (Real remaining = dt; remaining > 0;) {
        const Real speed = body.angularVelocity().length();
        const Real part = spinsSteadily || speed * remaining <= kMaxTurn ? remaining : kMaxTurn / speed;
        rotateFreely(body, part);
        remaining -= part;
    }
}

} // namespace kp
