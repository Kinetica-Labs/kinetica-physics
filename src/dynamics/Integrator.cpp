// Свободный полёт. Центр масс идёт по прямой, а вращение сложнее: момент импульса L стоит на месте, но у
// несимметричного тела угловая скорость ω = I⁻¹ L меняется, пока оно поворачивается. Так кувыркается брошенная книга.
//
// Hairer, Lubich, Wanner, «Geometric Numerical Integration», главы II, IV и VII.

#include "Integrator.hpp"

namespace kp {
namespace {

// Как меняется exp(u) v, когда поворот u получает добавку δ: на J δ × (exp(u) v). Здесь J δ; ряды по |u| ≤ kMaxTurn / 2.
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

} // namespace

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
