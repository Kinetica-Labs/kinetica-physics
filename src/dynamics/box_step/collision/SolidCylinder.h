#pragma once
// Цилиндр и отрезок — ось капсулы, ось второго цилиндра или ребро рельефа — без спуска GJK: у гладкой кромки тот сходится за десятки шагов.

#include <math/Vector3.h>

#include <algorithm>

namespace kp::boxstep {

struct SolidCylinder {
    Vector3 centre, axis;
    Real half = 0, rim = 0; // м

    Vector3 nearest(Vector3 p) const
    {
        const Vector3 d = p - centre;
        const Real y = axis.dot(d);
        const Vector3 flat = d - y * axis;
        const Real square = flat.lengthSquare();
        return centre + std::min(half, std::max(-half, y)) * axis + (square > rim * rim ? rim / sqrt(square) : 1) * flat;
    }
    // Место t отрезка at + t·along, |t| ≤ 1, ближайшее к цилиндру. Половина квадрата расстояния, ½ [|y| − half]₊² + ½ [ρ − rim]₊² (y — вдоль оси,
    // ρ — от неё), вдоль прямой выпукла, и корень её производной один: метод Ньютона, а где он выходит из вилки — деление её пополам.
    Real nearestAlong(Vector3 at, Vector3 along) const
    {
        constexpr Real kStraight = Real(1e-9); // косинус угла между нормалью и отрезком
        constexpr int kMost = 60;
        const Vector3 d = at - centre;
        const Real y = axis.dot(d), climb = axis.dot(along);
        const Vector3 flat = d - y * axis, run = along - climb * axis;
        const Real far = flat.lengthSquare(), drift = flat.dot(run), square = run.lengthSquare(), fine = kStraight * kStraight * along.lengthSquare();
        const auto inside = [](Real t) { return std::min(Real(1), std::max(Real(-1), t)); };
        Real low = -2, high = 2, t = square > 0 ? inside(-drift / square) : 0; // концы отрезка ещё не проверены
        for (int k = 0; k < kMost; ++k) {
            const Real rise = y + t * climb, over = std::max(Real(0), abs(rise) - half), out = drift + t * square, wide = far + t * (drift + out);
            Real value = rise < 0 ? -climb * over : climb * over, rate = over > 0 ? climb * climb : 0, gone = over * over;
            if (wide > rim * rim) {
                const Real reach = sqrt(wide), part = rim / reach;
                value += (1 - part) * out, rate += (1 - part) * square + part * out * out / wide, gone += (reach - rim) * (reach - rim);
            }
            if (value * value <= fine * gone || t == (value < 0 ? 1 : -1)) return t;
            (value < 0 ? low : high) = t;
            const Real next = inside(t - value / rate);
            t = next > low && next < high ? next : (std::max(low, Real(-1)) + std::min(high, Real(1))) / 2;
        }
        return t;
    }
    // Доли отрезка at + s·along, где он над боком цилиндра или над его торцом.
    void clip(Vector3 at, Vector3 along, bool cap, Real (&ends)[2]) const
    {
        const Vector3 d = at - centre;
        const Real y = axis.dot(d), slope = axis.dot(along);
        const auto keep = [&](Real from, Real till) { ends[0] = std::max(ends[0], std::min(from, till)), ends[1] = std::min(ends[1], std::max(from, till)); };
        if (!cap) {
            if (slope != 0) keep((-half - y) / slope, (half - y) / slope);
            return;
        }
        const Vector3 flat = d - y * axis, run = along - slope * axis;
        const Real a = run.lengthSquare(), b = run.dot(flat), square = b * b - a * (flat.lengthSquare() - rim * rim);
        if (a > 0 && square > 0) keep((-b - sqrt(square)) / a, (-b + sqrt(square)) / a);
    }
};

} // namespace kp::boxstep
