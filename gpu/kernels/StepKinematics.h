#pragma once
// Сдвиг тела в подшаге. Здесь только MotionState и SolverBody — простые данные, поэтому
// те же функции собираются и для видеокарты (gpu/): формула одна, ответ бит в бит один.

#include <body/MotionState.h>
#include "dynamics/realtime/SolverBody.h"

namespace kp::step_motion {

// Поза начала кадра или перед последним сдвигом: к ней шаг возвращается, если сдвиг приходится повторить.
struct Pose {
    Vector3 position, angularMomentum;
    Quaternion orientation;
};

// Момент импульса в мире: L = R I Rᵀ ω, кг·м²/с.
inline Vector3 momentumOf(const MotionState& body, Vector3 w) {
    const auto inverse = body.mass.inverseInertia;
    const Vector3 inertia{1 / inverse.x, 1 / inverse.y, 1 / inverse.z};
    return body.orientation.rotate(inertia.scaled(body.orientation.rotateInverse(w)));
}

// Тензор инерции вытянутого тела меняется при повороте. Направление шага берём в его середине.
inline void advancePose(MotionState& body, const SolverBody& state, Real h) {
    body.angularMomentum = momentumOf(body, state.w);
    body.position += h * state.v;
    const auto inverse = body.mass.inverseInertia;
    const bool round = inverse.x == inverse.y && inverse.y == inverse.z;
    const Vector3 turn = round ? h * state.w
                               : h * angularVelocityAt(
                                         body,
                                         (Quaternion::fromRotationVector((h / 2) * state.w) * body.orientation).unit());
    body.orientation = (Quaternion::fromRotationVector(turn) * body.orientation).unit();
}

// Тело сдвигается с найденными скоростями на h секунд. Момент импульса при повороте сохраняется, а угловая
// скорость пересчитывается по новой ориентации: это и есть гироскопический член. moved и turned — сдвиг и
// поворот от позы начала кадра origin, по ним контакт знает нынешний зазор.
inline void advanceBody(MotionState& body, SolverBody& s, const Pose& origin, Real h) {
    if (s.inverseMass == 0) { // тело без массы: движимое идёт как задано, неподвижное стоит
        if (isDriven(body)) {
            carryDriven(body, h);
            s.moved = body.position - origin.position;
            s.turned = body.orientation * origin.orientation.conjugate();
        }
        return;
    }
    advancePose(body, s, h);
    s.moved = body.position - origin.position;
    s.turned = body.orientation * origin.orientation.conjugate();
    s.w = body.angularVelocity();
    s.inverseInertia = inverseInertiaInWorld(body);
}

} // namespace kp::step_motion
