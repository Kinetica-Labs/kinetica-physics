#pragma once
// Единичный кватернион как ориентация тела: v_мир = q v_тело q*. Повороты образуют группу: произведение
// a * b — сначала b, потом a; тождество — identity(); обратный — inverse(). Законы группы проверяют
// случайные проверки свойств (tests/PropertyTests.cpp).

#include "math/Vector3.hpp"

namespace kp {

struct Quaternion {
    Real w = 1, x = 0, y = 0, z = 0;

    constexpr Quaternion() = default;
    constexpr Quaternion(Real w_, Real x_, Real y_, Real z_) : w(w_), x(x_), y(y_), z(z_) {}

    // Поворот пользователя туда и обратно (UserMath).
    template<class Theirs, class = IfReadAs<Theirs, Quaternion>> Quaternion(const Theirs& q)
        : Quaternion(UserMath<Theirs>::read(q)) {}
    template<class Theirs, class = IfWrittenFrom<Theirs, Quaternion>> operator Theirs() const {
        return UserMath<Theirs>::write(*this);
    }

    // Поворот, который ничего не поворачивает.
    static constexpr Quaternion identity() { return {}; }
    Quaternion conjugate() const { return {w, -x, -y, -z}; }
    // Обратный поворот: q * q.inverse() = identity(). Предусловие — кватернион единичный, как у всякой
    // ориентации; тогда обратный равен сопряжённому.
    Quaternion inverse() const { return conjugate(); }
    Quaternion unit() const {
        const Real n = sqrt(w * w + x * x + y * y + z * z);
        return {w / n, x / n, y / n, z / n};
    }
    // q v q* в развёрнутом виде: v + 2w (u × v) + 2 u × (u × v), где u = (x, y, z).
    Vector3 rotate(Vector3 v) const {
        const Vector3 u{x, y, z};
        const Vector3 t = 2.0 * u.cross(v);
        return v + w * t + u.cross(t);
    }
    Vector3 rotateInverse(Vector3 v) const { return conjugate().rotate(v); }

    // Поворот на вектор θ: вокруг оси θ / |θ| на угол |θ| — экспонента. Кватернион равен
    // (cos |θ|/2, θ · sin(|θ|/2) / |θ|). При малом угле множитель при θ — это 0/0; там он берётся из
    // ряда sin(a/2) / a = 1/2 − a²/48 + …, следующий член которого меньше точности числа.
    // Тело, которое вращается с постоянной угловой скоростью ω, за время t поворачивается ровно на ω t.
    static Quaternion fromRotationVector(Vector3 theta) {
        const Real angle = theta.length();
        const SinCos half = sinCos(angle / 2);
        constexpr Real kSmallAngle = Real(1e-4); // рад: при меньшем берётся ряд
        const Real scale = angle < kSmallAngle ? Real(0.5) - angle * angle / 48 : half.sin / angle;
        return {half.cos, scale * theta.x, scale * theta.y, scale * theta.z};
    }
    // Поворот, который переводит оси x, y, z в данную правую тройку единичных взаимно
    // перпендикулярных векторов. Из четырёх формул берётся та, где делитель наибольший
    // (Shepperd, «Quaternion from rotation matrix», J. Guidance and Control 1, 1978); знак
    // кватерниона при этом не выбирается: q и −q — один поворот.
    static Quaternion fromAxes(Vector3 x, Vector3 y, Vector3 z);
    // Кратчайший поворот единичного вектора from в единичный to.
    static Quaternion between(Vector3 from, Vector3 to);
};

// Точное равенство всех четырёх чисел. q и −q — один поворот, но разные кватернионы: равенство поворотов — не это.
inline bool operator==(Quaternion a, Quaternion b) { return a.w == b.w && a.x == b.x && a.y == b.y && a.z == b.z; }
inline bool operator!=(Quaternion a, Quaternion b) { return !(a == b); }

// Произведение Гамильтона: поворот b, затем a.
inline Quaternion operator*(Quaternion a, Quaternion b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

// Вектор поворота q, рад, длиной не больше π: обратное к fromRotationVector.
inline Vector3 rotationVector(Quaternion q) {
    const Real sign = q.w < 0 ? Real(-1) : Real(1);
    const Vector3 u = sign * Vector3{q.x, q.y, q.z};
    const Real sine = u.length();
    return (sine > 0 ? 2 * atan2(sine, sign * q.w) / sine : Real(2)) * u;
}

// χ = 2 sin(θ/2) — удвоенная длина векторной части кватерниона поворота now
// · thenᵀ: на столько метров на метр радиуса сместилась точка.
inline Real rotationChord(const Quaternion& now, const Quaternion& then) {
    const Quaternion turn = now * then.conjugate();
    return 2 * Vector3{turn.x, turn.y, turn.z}.length();
}

} // namespace kp
