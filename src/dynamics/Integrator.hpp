#pragma once
// Законы движения Ньютона и Эйлера: сила меняет импульс, импульс двигает тело.
//
//   p′ = F      x′ = p / m
//   L′ = τ      q′ = ½ ω q,   ω = I⁻¹ L
//
// Импульсы без сил не меняются вовсе, поэтому свободное тело не теряет ни импульса, ни момента импульса.

#include "body/Body.hpp"

namespace kp {

// Толчок: сила и момент действуют время dt.
inline void integrateMomentum(Body& body, Vector3 force, Vector3 torque, Real dt) {
    if (body.hasInfiniteMass()) return;
    body.linearMomentum += dt * force;
    body.angularMomentum += dt * torque;
}

// Полёт: тело движется время dt само по себе.
void integratePose(Body& body, Real dt);

// Тело через время t под постоянной силой: половина толчка, полёт, вторая половина (Штёрмер — Верле). Такая схема
// одинакова вперёд и назад во времени, и энергия в ней не уплывает, а парабола броска выходит точной.
inline Body bodyAfter(Body body, Vector3 force, Vector3 torque, Real t) {
    integrateMomentum(body, force, torque, t / 2);
    integratePose(body, t);
    integrateMomentum(body, force, torque, t / 2);
    return body;
}

// Наибольший поворот несимметричного тела за одну часть полёта, рад.
constexpr Real kMaxTurn = Real(0.25);

} // namespace kp
