#pragma once
// Цилиндр с отрезком — осью капсулы, осью второго цилиндра, ребром рельефа: где отрезок ближе всего к цилиндру
// и какая его часть лежит над боком или над торцом. Формулами, без спуска GJK: у гладкой кромки тот сходится
// за десятки шагов.

#include "SegmentPair.hpp"
#include "math/Vector3.hpp"

#include <algorithm>

namespace kp {

// Цилиндр с единичной осью axis вокруг centre; полудлина и радиус — в метрах.
struct SolidCylinder {
    Vector3 centre, axis;
    Real halfLength = 0, coreRadius = 0;

    // Ближайшая к p точка цилиндра: вдоль оси p ограничена полудлиной, поперёк — радиусом.
    Vector3 closestPoint(Vector3 p) const {
        const Vector3 fromCentre = p - centre;
        const Real y = axis.dot(fromCentre);
        const Vector3 radial = fromCentre - y * axis;
        const Real radialSquare = radial.lengthSquare();
        const Real radialScale = radialSquare > coreRadius * coreRadius ? coreRadius / sqrt(radialSquare) : 1;
        return centre + std::min(halfLength, std::max(-halfLength, y)) * axis + radialScale * radial;
    }

    // Место t отрезка at + t·along, |t| ≤ 1, ближайшее к цилиндру. Минимизируется половина квадрата расстояния
    //   f(t) = ½ [|y| − halfLength]₊² + ½ [ρ − coreRadius]₊²,
    // где y — координата вдоль оси, ρ — расстояние от неё. Вдоль прямой f выпукла и корень её производной один:
    // его ищет метод Ньютона, а шаг, вышедший из границ корня, заменяется делением этих границ пополам.
    Real closestParameter(Vector3 at, Vector3 along) const {
        constexpr Real kPerpendicular = Real(1e-9); // косинус угла между нормалью и отрезком: меньше — t найдено
        constexpr int kMaxIterations = 60;
        const AlongAxes line = alongAxes(at, along);
        const Real toleranceSquare = kPerpendicular * kPerpendicular * along.lengthSquare();

        Real lower = -2; // границы, между которыми лежит корень f′; шире отрезка, пока его концы не проверены
        Real upper = 2;
        Real t = line.sweepSquare > 0 ? SegmentPair::clampToUnit(-line.drift / line.sweepSquare) : 0;
        for (int i = 0; i < kMaxIterations; ++i) {
            const Derivatives f = derivativesAt(line, t);
            const bool isFound = f.first * f.first <= toleranceSquare * f.distanceSquare;
            // Если производная гонит наружу от конца отрезка, ближе, чем на конце, не будет.
            if (isFound || t == (f.first < 0 ? 1 : -1)) return t;
            (f.first < 0 ? lower : upper) = t;
            const Real newton = SegmentPair::clampToUnit(t - f.first / f.second);
            const Real middle = (std::max(lower, Real(-1)) + std::min(upper, Real(1))) / 2;
            t = newton > lower && newton < upper ? newton : middle;
        }
        return t;
    }

    // Сужает ends — доли отрезка at + s·along, |s| ≤ 1, — до части над торцом (overCap) или над боком цилиндра:
    // над боком отрезок лежит между плоскостями торцов, над торцом — внутри радиуса.
    void clip(Vector3 at, Vector3 along, bool overCap, Real (&ends)[2]) const {
        const AlongAxes line = alongAxes(at, along);
        const auto keep = [&](Real from, Real till) {
            ends[0] = std::max(ends[0], std::min(from, till));
            ends[1] = std::min(ends[1], std::max(from, till));
        };
        if (!overCap) {
            if (line.slope != 0) keep((-halfLength - line.y0) / line.slope, (halfLength - line.y0) / line.slope);
            return;
        }

        // ρ²(s) = coreRadius²  ⇔  a·s² + 2·b·s + c = 0
        const Real a = line.sweepSquare;
        const Real b = line.drift;
        const Real c = line.radiusSquare - coreRadius * coreRadius;
        const Real discriminant = b * b - a * c;
        if (a > 0 && discriminant > 0) keep((-b - sqrt(discriminant)) / a, (-b + sqrt(discriminant)) / a);
    }

private:
    // Отрезок at + t·along в осях цилиндра: вдоль оси y(t) = y0 + t·slope, а квадрат расстояния от оси
    // ρ²(t) = radiusSquare + 2·t·drift + t²·sweepSquare.
    struct AlongAxes {
        Real y0, slope;
        Real radiusSquare, drift, sweepSquare;
    };
    AlongAxes alongAxes(Vector3 at, Vector3 along) const {
        const Vector3 fromCentre = at - centre;
        const Real y = axis.dot(fromCentre);
        const Real slope = axis.dot(along);
        const Vector3 radial = fromCentre - y * axis;
        const Vector3 radialAlong = along - slope * axis;
        return {y, slope, radial.lengthSquare(), radial.dot(radialAlong), radialAlong.lengthSquare()};
    }

    // Производные f′ и f″ и удвоенное f — квадрат расстояния до цилиндра — в точке t.
    struct Derivatives {
        Real first, second, distanceSquare;
    };
    Derivatives derivativesAt(const AlongAxes& line, Real t) const {
        const Real y = line.y0 + t * line.slope;
        const Real pastCap = std::max(Real(0), abs(y) - halfLength);
        Derivatives f{y < 0 ? -line.slope * pastCap : line.slope * pastCap, pastCap > 0 ? line.slope * line.slope : 0,
                      pastCap * pastCap};

        const Real radialRate = line.drift + t * line.sweepSquare; // ρ·dρ/dt
        const Real radiusSquare = line.radiusSquare + t * (line.drift + radialRate);
        if (radiusSquare > coreRadius * coreRadius) {
            const Real radius = sqrt(radiusSquare);
            const Real share = coreRadius / radius;
            f.first += (1 - share) * radialRate;
            f.second += (1 - share) * line.sweepSquare + share * radialRate * radialRate / radiusSquare;
            f.distanceSquare += (radius - coreRadius) * (radius - coreRadius);
        }
        return f;
    }
};

} // namespace kp
