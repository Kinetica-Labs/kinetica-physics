#pragma once
// Матрица 3 × 3: тензор инерции тела в мире и обратный к нему.

#include "math/Vector3.hpp"

namespace kp {

struct Matrix3x3 {
    Vector3 rows[3];

    static Matrix3x3 fromColumns(Vector3 c0, Vector3 c1, Vector3 c2) {
        return {{{c0.x, c1.x, c2.x}, {c0.y, c1.y, c2.y}, {c0.z, c1.z, c2.z}}};
    }
    static Matrix3x3 diagonal(Vector3 d) { return {{{d.x, 0, 0}, {0, d.y, 0}, {0, 0, d.z}}}; }

    Vector3 column(int k) const;
    Real determinant() const { return rows[0].dot(rows[1].cross(rows[2])); }
    // Обратная матрица через присоединённую; вырожденной матрице обращение не положено.
    Matrix3x3 inverse() const;
};

inline Vector3 operator*(const Matrix3x3& m, Vector3 v) {
    return {m.rows[0].dot(v), m.rows[1].dot(v), m.rows[2].dot(v)};
}

inline Matrix3x3 operator*(const Matrix3x3& a, const Matrix3x3& b) {
    const auto rowOf = [&](Vector3 row) { return row.x * b.rows[0] + row.y * b.rows[1] + row.z * b.rows[2]; };
    return {{rowOf(a.rows[0]), rowOf(a.rows[1]), rowOf(a.rows[2])}};
}

// Решение x системы x₀ column0 + x₁ column1 + x₂ column2 = right по правилу Крамера.
inline Vector3 solveColumns(Vector3 column0, Vector3 column1, Vector3 column2, Vector3 right) {
    const Real determinant = column0.dot(column1.cross(column2));
    return (1 / determinant) * Vector3{right.dot(column1.cross(column2)), column0.dot(right.cross(column2)),
                                       column0.dot(column1.cross(right))};
}

} // namespace kp
