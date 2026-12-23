#include "RoundPairs.h"
#include "Segments.h"
#include "SolidCylinder.h"

#include <algorithm>

namespace kp::boxstep {
namespace {

// Касание отрезка rod + s·along со скруглением skin и тела со скруглением other: s — ближайшее место, across(s) — от него до ядра другого тела,
// ends — концы общего участка. Вдоль друг друга тела касаются отрезком, и точки — на его концах.
struct Rod {
    const PlacedPart &a, &b;
    const Within& within;
    Vector3 along;
    Real half, skin, other;
    bool onB; // отрезок — ось тела b

    template<class Across> Meeting touch(Real s, const Real (&ends)[2], const Across& across, Contact& to) const
    {
        const Vector3 up = across(s);
        constexpr Real kMet = Real(1e-9); // м: ядра вошли друг в друга, и нормали между ними нет
        const Real length = up.length(), sum = skin + other, gap = length - sum;
        if (length <= kMet) return Meeting::unknown;
        const Vector3 n = ((onB ? -1 : 1) / length) * up;
        if (within.excludes(gap, n)) return Meeting::apart;
        to.normal = narrow(n);
        const auto add = [&](Real place, Vector3 d, Real distance, std::uint32_t id) {
            const Vector3 middle = place * along + Real(0.5) * (1 + (skin - other) / distance) * d;
            addPoint(to, a, b, onB ? middle + (b.centre - a.centre) : middle, distance - sum, id);
        };
        if (!(half > 0) || !(ends[0] <= ends[1])) return add(s, up, length, 0), Meeting::touching;
        const Vector3 d[2] = {across(ends[0]), across(ends[1])};
        const Real distance[2] = {d[0].length(), d[1].length()};
        const bool flat = std::max(distance[0], distance[1]) <= length + kContactDistance && (ends[1] - ends[0]) * half > kContactDistance;
        if (!flat) add(s, up, length, 0);
        for (int k = 0; k < 2; ++k)
            if (flat || (distance[k] - sum <= within.margin && abs(ends[k] - s) * half > kContactDistance)) add(ends[k], d[k], distance[k], std::uint32_t(k + 1));
        return Meeting::touching;
    }
};

// Ось тела rod против цилиндра can. У второго цилиндра касается бок, если ближайшее место — не конец оси: нормаль поперёк неё.
Meeting onCylinder(const Rod& rod, const PartCore& core, const PlacedPart& can, const PartCore& shape, Contact& to)
{
    const Vector3 centre = rod.onB ? rod.b.centre : rod.a.centre;
    const SolidCylinder solid{can.centre - centre, can.axes[1], shape.half, shape.rim};
    const Real s = core.half > 0 ? solid.nearestAlong({}, rod.along) : 0;
    if (core.rim > 0 && abs(s) == 1) return Meeting::unknown;
    const auto across = [&](Real place) { const Vector3 p = place * rod.along; return solid.nearest(p) - p; };
    const Vector3 up = across(s);
    constexpr Real kShallow = Real(1e-3); // м: бок вошёл глубже — ближе может оказаться другой выход
    if (core.rim > 0 && up.length() < core.rim - kShallow) return Meeting::unknown;
    const Real upright = abs(up.dot(solid.axis)), length = up.length();
    Real ends[2] = {-1, 1};
    if (upright > Real(0.999) * length || upright < Real(0.001) * length) solid.clip({}, rod.along, upright > length / 2, ends);
    else ends[0] = 1, ends[1] = -1; // кромка: одна точка
    return rod.touch(s, ends, across, to);
}

} // namespace

Meeting collideRounds(const PlacedPart& a, const PartCore& coreA, const PlacedPart& b, const PartCore& coreB, const Within& within, Contact& to)
{
    const Rod first{a, b, within, coreA.half * a.axes[1], coreA.half, coreA.skin + coreA.rim, coreB.skin, false};
    if (coreB.rim > 0) {
        if (const Meeting met = onCylinder(first, coreA, b, coreB, to); met != Meeting::unknown || coreA.rim == 0) return met;
    }
    if (coreA.rim > 0) return onCylinder({a, b, within, coreB.half * b.axes[1], coreB.half, coreB.skin + coreB.rim, coreA.skin, true}, coreB, a, coreA, to);
    const Segments axes(first.along, coreB.half * b.axes[1], a.centre - b.centre);
    const Real from = axes.onA(-1), till = axes.onA(1), ends[2] = {std::min(from, till), std::max(from, till)}, none[2] = {1, -1};
    return first.touch(axes.nearest(), coreB.half > 0 ? ends : none, [&](Real s) { return axes.across(s); }, to);
}

} // namespace kp::boxstep
