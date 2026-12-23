#pragma once
// Торец цилиндра, весь близкий к грани оболочки: общая часть его круга и грани. Опорная плоскость — та из двух, зазор до которой больше.

#include "AboveHull.h"
#include "ReducePatch.h"
#include <math/SmallVector.h>

#include <algorithm>
#include <limits>

namespace kp::boxstep {

class CapPatch {
public:
    // slant и sine — косинус и синус угла между осью цилиндра и нормалью грани.
    CapPatch(const AboveHull& pair, const HullFace& of, Real slant, Real sine) : at(pair), face(of)
    {
        constexpr Real kUpright = Real(1e-4); // синус: у стоящего самое низкое место — случайное, и точки держатся за тело
        const Vector3 n = face.normal, axis = slant < 0 ? -at.axis : at.axis; // от торца внутрь цилиндра
        m_low = at.core.rim * (sine > kUpright ? (1 / sine) * (abs(slant) * axis - n) : at.inward(at.body.axes[0]));
        m_side = axis.cross(m_low), m_centre = at.centre - (at.core.half + at.core.skin) * axis;
        Real top = -std::numeric_limits<Real>::infinity(); // самое близкое к торцу место грани
        for (int k = 0; k < face.count; ++k) top = std::max(top, axis.dot(at.corner(face, k)));
        const Real lowest = n.dot(m_centre + m_low) - face.offset;
        m_axis = axis, m_up = axis.dot(m_centre) - top > lowest + kContactDistance ? axis : n;
    }
    // Ложь — торец не над гранью.
    bool take(const Within& within, const Contact* before, Contact& to)
    {
        int inside = 0;
        constexpr Real kQuarter[4][2] = {{1, 0}, {0, 1}, {-1, 0}, {0, -1}};
        for (std::uint32_t k = 0; k < 4; ++k) inside += addRim(kQuarter[k][0], kQuarter[k][1], k + 2, within.margin);
        if (inside < 4) addCrossings(within.margin), addCorners(within.margin);
        const int count = int(m_spots.size());
        if (count == 0) return false;
        PatchIndices chosen{{0, 1, 2, 3}, count};
        if (count > 4 && !sameChoice(before, count, [&](int i) { return m_spots[size_t(i)].id; }, chosen)) {
            StepArray<reduction::Vertex> points;
            points.reserve(size_t(count));
            for (int i = 0; i < count; ++i) points.push_back({narrow(m_spots[size_t(i)].at), float(m_spots[size_t(i)].gap), i});
            chosen = reduction::choose(points, narrow(m_up));
        }
        at.face(to, m_up);
        for (int k = 0; k < chosen.count; ++k) {
            const Spot& spot = m_spots[size_t(chosen.ids[size_t(k)])];
            at.add(to, spot.at, m_up, spot.gap, spot.id);
        }
        return true;
    }

private:
    struct Spot {
        Vector3 at; // на торце
        Real gap;
        std::uint32_t id;
    };
    void add(Vector3 p, Real gap, std::uint32_t id, Real margin)
    {
        if (gap <= margin) m_spots.push_back({p, gap, id});
    }
    // Место кромки centre + cosine·low + sine·side; ответ — над гранью ли оно. На стороне skip оно лежит.
    bool addRim(Real cosine, Real sine, std::uint32_t id, Real margin, int skip = -1)
    {
        const Vector3 p = m_centre + cosine * m_low + sine * m_side;
        if (!at.holds(face, p, skip)) return false;
        return add(p, (face.normal.dot(p) - face.offset) / face.normal.dot(m_up), id, margin), true;
    }
    // Кромка над сторонами грани: A cos φ + B sin φ = C.
    void addCrossings(Real margin)
    {
        for (int k = 0; k < face.count; ++k) {
            const Vector3 out = at.side(face, k);
            const Real a = out.dot(m_low), b = out.dot(m_side), c = -out.dot(m_centre - at.corner(face, k)), square = a * a + b * b;
            if (square <= c * c) continue;
            const Real root = sqrt(square - c * c);
            for (int sign : {-1, 1}) addRim((a * c - sign * b * root) / square, (b * c + sign * a * root) / square, 6u + 2 * std::uint32_t(k) + (sign > 0), margin, k);
        }
    }
    // Углы грани под торцом.
    void addCorners(Real margin)
    {
        for (int k = 0; k < face.count; ++k) {
            const Vector3 q = at.corner(face, k);
            const Real gap = m_axis.dot(m_centre - q) / m_axis.dot(m_up);
            const Vector3 p = q + gap * m_up;
            if ((p - m_centre).lengthSquare() <= at.core.rim * at.core.rim) add(p, gap, 0x100u + std::uint32_t(k), margin);
        }
    }

    const AboveHull& at;
    const HullFace& face;
    Vector3 m_centre, m_low, m_side, m_axis, m_up; // торец: центр на поверхности, два радиуса; ось внутрь цилиндра; нормаль касания
    SmallVector<Spot, 16> m_spots;
};

} // namespace kp::boxstep
