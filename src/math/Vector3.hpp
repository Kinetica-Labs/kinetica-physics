#pragma once
// Вектор в трёхмерном пространстве.

#include "math/UserMath.hpp"
#include "math/math_functions.hpp"

namespace kp {

struct Vector3 {
    Real x = 0, y = 0, z = 0;

    constexpr Vector3() = default;
    constexpr Vector3(Real x_, Real y_, Real z_) : x(x_), y(y_), z(z_) {}

    // Вектор пользователя туда и обратно (UserMath).
    template<class Theirs, class = IfReadAs<Theirs, Vector3>> Vector3(const Theirs& v)
        : Vector3(UserMath<Theirs>::read(v)) {}
    template<class Theirs, class = IfWrittenFrom<Theirs, Vector3>> operator Theirs() const {
        return UserMath<Theirs>::write(*this);
    }

    // Координата по номеру оси: 0 — x, 1 — y, 2 — z.
    Real operator[](int axis) const { return axis == 0 ? x : axis == 1 ? y : z; }

    Real dot(Vector3 other) const { return x * other.x + y * other.y + z * other.z; }
    Vector3 cross(Vector3 other) const {
        return {y * other.z - z * other.y, z * other.x - x * other.z, x * other.y - y * other.x};
    }
    Real lengthSquare() const { return dot(*this); }
    Real length() const { return sqrt(dot(*this)); }
    // Наибольшая из трёх координат.
    Real largest() const {
        const Real ofTwo = x > y ? x : y;
        return ofTwo > z ? ofTwo : z;
    }
    // Покомпонентное произведение: этот вектор как диагональная матрица, применённая к другому.
    Vector3 scaled(Vector3 other) const { return {x * other.x, y * other.y, z * other.z}; }
};

inline Vector3 operator+(Vector3 a, Vector3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vector3 operator-(Vector3 a, Vector3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vector3 operator-(Vector3 v) { return {-v.x, -v.y, -v.z}; }
inline Vector3 operator*(Real s, Vector3 v) { return {s * v.x, s * v.y, s * v.z}; }
inline Vector3& operator+=(Vector3& a, Vector3 b) { return a = a + b; }
inline Vector3& operator-=(Vector3& a, Vector3 b) { return a = a - b; }

inline bool operator==(Vector3 a, Vector3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }
inline bool operator!=(Vector3 a, Vector3 b) { return !(a == b); }
inline bool isZero(Vector3 v) { return v.x == 0 && v.y == 0 && v.z == 0; }

// Меньшее и большее по каждой оси.
inline Vector3 smaller(Vector3 a, Vector3 b) {
    return {a.x < b.x ? a.x : b.x, a.y < b.y ? a.y : b.y, a.z < b.z ? a.z : b.z};
}
inline Vector3 larger(Vector3 a, Vector3 b) {
    return {a.x > b.x ? a.x : b.x, a.y > b.y ? a.y : b.y, a.z > b.z ? a.z : b.z};
}

} // namespace kp
