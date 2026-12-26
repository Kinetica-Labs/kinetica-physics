#pragma once
// Движение тела: где оно и какие у него импульсы. Простые данные без указателей.

#include "body/MassProperties.hpp"
#include "math/Matrix3x3.hpp"
#include "math/Quaternion.hpp"

namespace kp {

struct MotionState {
    Vector3 position;        // центр масс, м
    Quaternion orientation;  // из осей тела в оси мира
    Vector3 linearMomentum;  // p, кг·м/с
    Vector3 angularMomentum; // L вокруг центра масс, в осях мира, кг·м²/с
    MassProperties mass;     // в главных осях инерции: они и есть оси тела

    // Заданные скорости тела без массы, м/с и рад/с: платформа, дверь, захват робота. Сдвинуть или остановить его
    // ничто не может. У тела с массой эти поля не читаются.
    Vector3 drivenVelocity;
    Vector3 drivenSpin;

    // Силы такое тело не сдвинут: пол, стена, платформа. Стоит оно или едет само, говорит isDriven.
    bool hasInfiniteMass() const { return mass.inverseMass == 0; }

    Vector3 linearVelocity() const { return hasInfiniteMass() ? drivenVelocity : mass.inverseMass * linearMomentum; }
    Vector3 angularVelocity() const { return hasInfiniteMass() ? drivenSpin : inverseInertiaTimes(angularMomentum); }

    // I⁻¹ v в осях мира. В осях тела тензор инерции диагонален, поэтому вектор переходит туда и обратно.
    Vector3 inverseInertiaTimes(Vector3 v) const {
        return orientation.rotate(mass.inverseInertia.scaled(orientation.rotateInverse(v)));
    }

    // Угловое ускорение без внешних моментов: α = I⁻¹ (L × ω). У тела с неравными главными моментами угловая скорость
    // меняется и сама по себе; так кувыркается подброшенная книга.
    Vector3 freeAngularAcceleration() const {
        return hasInfiniteMass() ? Vector3{} : inverseInertiaTimes(angularMomentum.cross(angularVelocity()));
    }
};

inline bool isDriven(const MotionState& body) {
    return body.hasInfiniteMass() && !(isZero(body.drivenVelocity) && isZero(body.drivenSpin));
}

// I в осях мира, кг·м²: R diag(I) Rᵀ, по столбцам.
inline Matrix3x3 inertiaInWorld(const MotionState& body) {
    const Vector3 inverse = body.mass.inverseInertia;
    const Vector3 moments{1 / inverse.x, 1 / inverse.y, 1 / inverse.z};
    const auto column = [&](Vector3 axis) {
        return body.orientation.rotate(moments.scaled(body.orientation.rotateInverse(axis)));
    };
    return Matrix3x3::fromColumns(column({1, 0, 0}), column({0, 1, 0}), column({0, 0, 1}));
}

// I⁻¹ в осях мира целой матрицей: проходам решателя она нужна тысячи раз за кадр.
inline Matrix3x3 inverseInertiaInWorld(const MotionState& body) {
    return Matrix3x3::fromColumns(body.inverseInertiaTimes({1, 0, 0}), body.inverseInertiaTimes({0, 1, 0}),
                                  body.inverseInertiaTimes({0, 0, 1}));
}

// Такое тело идёт заданными скоростями. Неподвижное не трогается вовсе: его поза обязана остаться прежней бит в бит.
inline void carryDriven(MotionState& body, Real dt) {
    if (!isDriven(body)) return;
    body.position += dt * body.drivenVelocity;
    if (!isZero(body.drivenSpin))
        body.orientation = (Quaternion::fromRotationVector(dt * body.drivenSpin) * body.orientation).unit();
}

} // namespace kp
