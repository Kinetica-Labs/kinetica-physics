#pragma once
// Состояние движения тела: поза, импульсы, масса и заданные скорости. Простые данные без указателей —
// их можно копировать на устройство целиком, и формулы движения ниже общие для CPU и GPU.

#include <body/MassProperties.h>
#include <math/Matrix3x3.h>
#include <math/Quaternion.h>

namespace kp {

struct MotionState {
    Vector3 position;        // центр масс, м
    Quaternion orientation;  // оси тела -> мир
    Vector3 linearMomentum;  // p, кг·м/с
    Vector3 angularMomentum; // L относительно центра масс, в мировых осях, кг·м²/с
    MassProperties mass;
    // Заданные скорости тела без массы (плотность ноль), м/с и рад/с, в мировых осях. Такое тело идёт с
    // ними точно как задано — силы и удары их не меняют, — а остальные тела отвечают на него как на
    // движущуюся опору: платформа, дверь, захват робота, ведомый программой (kinematic body в Jolt,
    // ReactPhysics3D и Box3D). Неподвижное тело — то же тело с нулевыми скоростями. У тела с массой
    // скорости выводятся из импульсов, и эти поля не читаются.
    Vector3 drivenVelocity;
    Vector3 drivenSpin;

    // Тело без массы: силы его не двигают. Стоит оно или идёт с заданной скоростью — isDriven(тело).
    bool isStatic() const { return mass.inverseMass == 0; }
    Vector3 linearVelocity() const { return isStatic() ? drivenVelocity : mass.inverseMass * linearMomentum; }
    Vector3 angularVelocity() const {
        return isStatic() ? drivenSpin
                          : orientation.rotate(mass.inverseInertia.scaled(orientation.rotateInverse(angularMomentum)));
    }
};

// Идёт ли тело без массы с заданной скоростью (drivenVelocity, drivenSpin).
inline bool isDriven(const MotionState& body) {
    const Vector3& v = body.drivenVelocity;
    const Vector3& w = body.drivenSpin;
    return body.isStatic() && (v.x != 0 || v.y != 0 || v.z != 0 || w.x != 0 || w.y != 0 || w.z != 0);
}
// ω при заданной ориентации: L переводится в оси тела, делится на моменты, возвращается в мир.
inline Vector3 angularVelocityAt(const MotionState& body, Quaternion q) {
    return q.rotate(body.mass.inverseInertia.scaled(q.rotateInverse(body.angularMomentum)));
}
// I⁻¹ в мировых осях, применённый к вектору: R diag(1/I) Rᵀ v.
inline Vector3 inverseInertiaTimes(const MotionState& body, Vector3 v) {
    return body.orientation.rotate(body.mass.inverseInertia.scaled(body.orientation.rotateInverse(v)));
}
// Обратный тензор инерции в мире целой матрицей: решателю с проходами он нужен тысячи раз за кадр.
inline Matrix3x3 inverseInertiaInWorld(const MotionState& body) {
    return Matrix3x3::fromColumns(inverseInertiaTimes(body, {1, 0, 0}), inverseInertiaTimes(body, {0, 1, 0}),
                                  inverseInertiaTimes(body, {0, 0, 1}));
}
// Тело без массы идёт с заданными скоростями: x += v dt, поворот — точная экспонента ω dt. Неподвижное не
// трогается вовсе: его поза обязана остаться прежней бит в бит.
inline void carryDriven(MotionState& body, Real dt) {
    if (!isDriven(body)) return;
    body.position += dt * body.drivenVelocity;
    if (body.drivenSpin.x != 0 || body.drivenSpin.y != 0 || body.drivenSpin.z != 0)
        body.orientation = (Quaternion::fromRotationVector(dt * body.drivenSpin) * body.orientation).unit();
}

} // namespace kp
