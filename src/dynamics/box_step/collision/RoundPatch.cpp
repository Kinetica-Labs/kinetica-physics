#include "RoundPatch.h"
#include "AboveHull.h"
#include "CapPatch.h"
#include "HullDescent.h"
#include "RoundPairs.h"
#include "Segments.h"
#include "SolidCylinder.h"

#include <algorithm>
#include <limits>

namespace kp::boxstep {
namespace {

using Span = AboveHull::Span;

// Круглое тело против одной оболочки. Память спуска — от этой же пары в прошлом кадре.
struct OverHull {
    const AboveHull& at;
    const Within& within;
    const Contact* before;
    SimplexCache& simplex;
    Contact& to;
    static constexpr Real kMet = Real(1e-9);     // м: ядра ближе — вошли друг в друга, и нормали между ними нет
    static constexpr Real kShallow = Real(1e-3); // м: ядро глубже в оболочке — ближе может оказаться выход и не через эту грань

    // Одна точка: p на оболочке, n — от неё к телу.
    Meeting point(const HullFace& face, Vector3 p, Vector3 n, Real gap) const
    {
        if (within.excludes(gap, at.fromA(n)) || !at.nearest(face, p, n)) return Meeting::apart;
        return at.face(to, n), at.add(to, p + gap * n, n, gap, 0), Meeting::touching;
    }
    // То же, когда up — от p до ближайшей точки ядра.
    Meeting touchAt(const HullFace& face, Vector3 p, Vector3 up) const
    {
        const Real length = up.length();
        return length > kMet ? point(face, p, (1 / length) * up, length - at.core.skin) : Meeting::unknown;
    }
    Meeting descend(const HullFace& face) const
    {
        HullDescent descent(at);
        if (!descent.run(before, simplex, within.margin + at.core.skin)) return Meeting::unknown;
        if (descent.beyond()) return within.far = descent.distance() - at.core.skin, Meeting::apart;
        return touchAt(face, descent.onHull(), descent.towards());
    }

    Meeting ball(const HullFace& face, Real lowest) const
    {
        if (at.holds(face, at.centre)) return at.face(to, face.normal), at.add(to, at.centre - at.core.skin * face.normal, face.normal, lowest, 0), Meeting::touching;
        if (!at.facet) return descend(face);
        Real w[3];
        const Vector3 p[3] = {at.corner(face, 0), at.corner(face, 1), at.corner(face, 2)};
        gjk::closestOnTriangle(p[0] - at.centre, p[1] - at.centre, p[2] - at.centre, w[0], w[1], w[2]);
        const Vector3 nearest = w[0] * p[0] + w[1] * p[1] + w[2] * p[2];
        return touchAt(face, nearest, at.centre - nearest);
    }

    // Ближайшие места стороны треугольника рельефа и ядра капсулы или цилиндра — p и p + up; along — доля стороны от середины, −1…1.
    struct Edge {
        Vector3 p, up;
        Real along;
    };
    // Ядро ужато на less.
    Edge nearEdge(const HullFace& face, int k, Real less) const
    {
        const PartCore& core = at.core;
        const Vector3 half = Real(0.5) * (at.corner(face, k + 1) - at.corner(face, k)), middle = at.corner(face, k) + half;
        if (core.rim > 0) {
            const SolidCylinder solid{at.centre, at.axis, core.half - less, core.rim - less};
            const Real s = solid.nearestAlong(middle, half);
            const Vector3 place = middle + s * half;
            return {place, solid.nearest(place) - place, s};
        }
        const Segments pair(half, core.half * at.axis, middle - at.centre);
        const Real s = pair.nearest();
        return {middle + s * half, pair.across(s), s};
    }
    // Ближайшая из сторон; side — с какой начать и какая вышла. Дальше искать незачем, если треугольник весь за плоскостью через p поперёк up
    // или ядро уже достало до стороны.
    Edge nearEdges(const HullFace& face, Real less, int& side) const
    {
        Edge best{};
        Real least = std::numeric_limits<Real>::infinity();
        for (int i = 0, first = side, k = side; i < 3; ++i) {
            const Edge edge = nearEdge(face, k, less);
            if (const Real square = edge.up.lengthSquare(); square < least) least = square, best = edge, side = k;
            if (least <= kMet * kMet || edge.up.dot(at.corner(face, (k + 2) % 3) - edge.p) <= 0) break;
            k = i ? 3 - first - k : (k + (edge.along == -1 ? 2 : 1)) % 3; // за концом стороны — соседняя
        }
        return best;
    }
    // У цилиндра скругления почти нет, и у лежащего на ребре расстояние — ноль: нормаль даёт цилиндр чуть меньше, зазор вдоль неё — настоящий.
    Meeting overEdges(const HullFace& face) const
    {
        int side = 0;
        Real most = -std::numeric_limits<Real>::infinity();
        for (int k = 0; k < face.count; ++k)
            if (const Real out = at.side(face, k).dot(at.centre - at.corner(face, k)); out > most) most = out, side = k;
        const Edge edge = nearEdges(face, 0, side);
        if (edge.up.lengthSquare() > kMet * kMet || at.core.rim == 0) return touchAt(face, edge.p, edge.up);
        const Edge inner = nearEdges(face, std::min(kShallow, std::min(at.core.half, at.core.rim) / 2), side);
        const Real length = inner.up.length();
        if (!(length > kMet)) return Meeting::unknown;
        const Vector3 n = (1 / length) * inner.up;
        return point(face, inner.p, n, n.dot(at.centre - inner.p) - at.reach(n));
    }

    // Линия касания капсулы или боковой поверхности цилиндра: line + s·along, |s| ≤ 1, — на поверхности. Самое низкое её место — над гранью
    // или там, где рельеф за стороной грани продолжается, — касание граней; иначе — ребро или вершина.
    Meeting line(const HullFace& face, Vector3 line, Vector3 along, Real lowest) const
    {
        const Span span = at.over(face, line, along);
        const auto edge = [&] { return at.facet ? overEdges(face) : descend(face); };
        if (span.empty()) {
            bool continued = at.facet;
            for (int k = 0; k < face.count && continued; ++k) {
                const Vector3 out = at.side(face, k);
                continued = out.dot(line - at.corner(face, k)) + abs(out.dot(along)) <= 0 || at.continued(k);
            }
            return continued ? Meeting::apart : edge();
        }
        const auto height = [&](Real place) { return face.normal.dot(line + place * along) - face.offset; };
        const Real place[2] = {span.from, span.till}, gap[2] = {height(span.from), height(span.till)};
        const int low = gap[1] < gap[0], cut = low ? span.cutTill : span.cutFrom;
        if (gap[low] > lowest + kContactDistance && !(cut >= 0 && at.continued(cut))) return edge();
        if (within.excludes(gap[low], at.fromA(face.normal))) return within.far = lowest, Meeting::apart;
        at.face(to, face.normal);
        const bool shrunk = (place[1] - place[0]) * at.core.half <= kContactDistance;
        for (int k = 0; k < 2; ++k)
            if (gap[k] <= within.margin && (!shrunk || k == low)) at.add(to, line + place[k] * along, face.normal, gap[k], std::uint32_t(k));
        return Meeting::touching;
    }

    // Треугольник рельефа, ни одна плоскость которого тело от него не отделяет (FacetPatch), или самая далёкая от тела грань оболочки.
    Meeting run() const
    {
        if (at.facet) return on(at.facet->face);
        int best = 0;
        Real most = -std::numeric_limits<Real>::infinity();
        for (int f = 0; f < at.hull.faceCount; ++f) {
            const HullFace& face = at.hull.faces[f];
            if (const Real gap = face.normal.dot(at.centre) - face.offset - at.reach(face.normal); gap > most) most = gap, best = f;
        }
        if (within.excludes(most, at.fromA(at.hull.faces[best].normal))) return Meeting::apart;
        return on(at.hull.faces[best]);
    }
    Meeting on(const HullFace& face) const
    {
        const PartCore& core = at.core;
        const Vector3 n = face.normal;
        const Real height = n.dot(at.centre) - face.offset, lowest = height - at.reach(n);
        if (at.facet && height < 0) return Meeting::apart; // под рельефом тело выталкивает только треугольник над ним
        if (core.half == 0 && core.rim == 0) return ball(face, lowest);
        if (!at.facet && lowest + core.skin < -kShallow) return Meeting::unknown;
        const Vector3 along = core.half * at.axis, under = at.centre - core.skin * n;
        if (core.rim == 0) return line(face, under, along, lowest);
        const Real slant = n.dot(at.axis), sine = sqrt(std::max(Real(0), 1 - slant * slant));
        if (2 * core.rim * sine > within.margin) return line(face, under + (core.rim / sine) * (slant * at.axis - n), along, lowest);
        return CapPatch(at, face, slant, sine).take(within, before, to) ? Meeting::touching : at.facet ? overEdges(face) : descend(face);
    }
};

// Шар и брусок: ближайшая точка бруска — центр шара, прижатый к его полуразмерам. unknown — центр внутри.
Meeting ballOnBox(const OverHull& pair)
{
    const Vector3 h = pair.at.ground.half, c = pair.at.centre;
    const auto pressed = [](Real x, Real most) { return std::min(most, std::max(-most, x)); };
    const Vector3 nearest{pressed(c.x, h.x), pressed(c.y, h.y), pressed(c.z, h.z)};
    return pair.touchAt(pair.at.hull.faces[0], nearest, c - nearest);
}

} // namespace

Meeting collideRound(const PlacedPart& a, const PartCore& coreA, const PlacedPart& b, const PartCore& coreB, const Within& within, const Contact* before,
                     SimplexCache& simplex, Contact& to)
{
    if (coreA.hull && coreB.hull) return Meeting::unknown;
    const bool second = !coreA.hull; // оболочка — тело b
    const PlacedPart &ground = second ? b : a, &round = second ? a : b;
    const PartCore &shape = second ? coreB : coreA, &core = second ? coreA : coreB;
    if (const Real gap = shape.facet ? Real(0) : (b.centre - a.centre).length() - a.radius - b.radius; gap > within.margin) return within.far = gap, Meeting::apart;
    if (!shape.hull) return collideRounds(a, coreA, b, coreB, within, to);
    if (shape.skin > 0) return Meeting::unknown;
    const AboveHull at(ground, shape, round, core, second);
    const OverHull pair{at, within, before, simplex, to};
    if (core.half == 0 && core.rim == 0 && ground.isBox())
        if (const Meeting met = ballOnBox(pair); met != Meeting::unknown) return met;
    return pair.run();
}

} // namespace kp::boxstep
