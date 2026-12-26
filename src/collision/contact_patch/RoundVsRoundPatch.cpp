// Два круглых тела. Тело толще своей оси на радиус скругления (у цилиндра — и на радиус ядра): расстояние от оси
// одного до оси или цилиндра другого за вычетом радиусов — зазор, направление — нормаль. Вдоль друг друга тела
// касаются отрезком, и точки стоят на концах общего участка.

#include "RoundVsRoundPatch.hpp"
#include "collision/narrowphase/SegmentPair.hpp"
#include "collision/narrowphase/SolidCylinder.hpp"
#include "math/Tolerances.hpp"

#include <algorithm>

namespace kp {
namespace {

// Ось одного из тел — отрезок s·along, |s| ≤ 1, от центра тела. Тело толще оси на radius, другое — на otherRadius.
struct Rod {
    const PlacedPart &partA, &partB;
    const Within& within;
    Vector3 along; // половина оси: от середины к концу
    Real halfLength, radius, otherRadius;
    bool isOnB; // ось — тела b

    // Ставит нормаль и точки касания. s — ближайшее к другому телу место оси; toCore(s) — вектор от места s оси к
    // ядру другого тела; ends — доли оси, где тела прилегают друг к другу; пусто, если ends[0] > ends[1].
    template<class ToCore> TouchResult touch(Real s, const Real (&ends)[2], const ToCore& toCore, Contact& to) const {
        const Vector3 closest = toCore(s);
        const Real length = closest.length();
        const Real gap = length - (radius + otherRadius);
        if (length <= kCoincident) return TouchResult::Unknown;
        const Vector3 n = ((isOnB ? -1 : 1) / length) * closest; // нормаль — от тела a к телу b
        if (within.excludes(gap, n)) return TouchResult::Apart;
        to.normal = toFloat(n);

        if (!(halfLength > 0) || !(ends[0] <= ends[1])) {
            addContactPoint(to, s, closest, length, 0);
            return TouchResult::Touching;
        }
        // Тела лежат вдоль друг друга, если на концах общего участка расстояние не больше, чем у ближайшего места:
        // тогда точки стоят на концах. Иначе — точка у ближайшего места и те концы, что в запасе и далеки от неё.
        const Vector3 atEnd[2] = {toCore(ends[0]), toCore(ends[1])};
        const Real distance[2] = {atEnd[0].length(), atEnd[1].length()};
        const bool isAlong = std::max(distance[0], distance[1]) <= length + kContactDistance &&
                             (ends[1] - ends[0]) * halfLength > kContactDistance;
        if (!isAlong) addContactPoint(to, s, closest, length, 0);
        for (int k = 0; k < 2; ++k) {
            const bool isNear = distance[k] - (radius + otherRadius) <= within.maxSeparation &&
                                abs(ends[k] - s) * halfLength > kContactDistance;
            if (isAlong || isNear) addContactPoint(to, ends[k], atEnd[k], distance[k], std::uint32_t(k + 1));
        }
        return TouchResult::Touching;
    }

private:
    // Точка на середине между поверхностями: place — место на оси, toCore — вектор от него к ядру другого тела,
    // distance — его длина.
    void addContactPoint(Contact& to, Real place, Vector3 toCore, Real distance, std::uint32_t id) const {
        const Vector3 middle = place * along + Real(0.5) * (1 + (radius - otherRadius) / distance) * toCore;
        const Vector3 fromCentreA = isOnB ? middle + (partB.centre - partA.centre) : middle;
        addPoint(to, partA, partB, fromCentreA, distance - (radius + otherRadius), id);
    }
};

// Ось одного из тел (в a или b — по isOnB) как стержень: она — отрезок, а другое тело учитывается скруглением.
Rod axisOf(const PlacedPart& a, const PartCore& coreA, const PlacedPart& b, const PartCore& coreB, const Within& within,
           bool isOnB) {
    const PlacedPart& part = isOnB ? b : a;
    const PartCore& own = isOnB ? coreB : coreA;
    const PartCore& other = isOnB ? coreA : coreB;
    const Real radius = own.roundingRadius + own.coreRadius;
    return {a, b, within, own.halfLength * part.axes[1], own.halfLength, radius, other.roundingRadius, isOnB};
}

// Ось тела rod против цилиндра. Вектор до цилиндра вдоль его оси — касается торец, поперёк — бок; иначе ближайшее
// место — кромка, и точка одна. Если сам rod — цилиндр, он должен касаться боком: у его торцов решает общий поиск.
TouchResult onCylinder(const Rod& rod, const PartCore& rodCore, const PlacedPart& cylinder,
                       const PartCore& cylinderCore, Contact& to) {
    constexpr Real kFacesCap = Real(0.999);    // |cos| угла вектора до цилиндра и его оси, выше — торец
    constexpr Real kFacesSide = Real(0.001);   // ниже — бок

    // Всё считается от центра стержня: середина его оси — в нуле (отсюда {} у closestParameter и clip).
    const Vector3 rodCentre = rod.isOnB ? rod.partB.centre : rod.partA.centre;
    const SolidCylinder solid{cylinder.centre - rodCentre, cylinder.axes[1], cylinderCore.halfLength,
                              cylinderCore.coreRadius};
    const Real s = rodCore.halfLength > 0 ? solid.closestParameter({}, rod.along) : 0;
    if (rodCore.coreRadius > 0 && abs(s) == 1) return TouchResult::Unknown;
    const auto toCylinder = [&](Real place) {
        const Vector3 p = place * rod.along;
        return solid.closestPoint(p) - p;
    };
    const Vector3 closest = toCylinder(s);
    const Real length = closest.length();
    if (rodCore.coreRadius > 0 && length < rodCore.coreRadius - kShallowDepth) return TouchResult::Unknown;

    const Real alongAxis = abs(closest.dot(solid.axis));
    const bool isOverCap = alongAxis > kFacesCap * length;
    const bool isOverSide = alongAxis < kFacesSide * length;
    Real ends[2] = {-1, 1};
    if (isOverCap || isOverSide) {
        solid.clip({}, rod.along, isOverCap, ends);
    } else {
        ends[0] = 1; // кромка: общего участка нет
        ends[1] = -1;
    }
    return rod.touch(s, ends, toCylinder, to);
}

// Оси двух тел, ни одно из которых не цилиндр: общий участок — часть оси a, на которую ложится ось b.
TouchResult onAxes(const Rod& rodA, const PartCore& coreB, Contact& to) {
    const SegmentPair axes(rodA.along, coreB.halfLength * rodA.partB.axes[1], rodA.partA.centre - rodA.partB.centre);
    const Real from = axes.parameterOnA(-1);
    const Real till = axes.parameterOnA(1);
    const Real shared[2] = {std::min(from, till), std::max(from, till)};
    const Real none[2] = {1, -1};
    return rodA.touch(
        axes.closestParameter(), coreB.halfLength > 0 ? shared : none, [&](Real s) { return axes.vectorToB(s); }, to);
}

} // namespace

TouchResult collideTwoRounds(const PlacedPart& a, const PartCore& coreA, const PlacedPart& b, const PartCore& coreB,
                             const Within& within, Contact& to) {
    // Цилиндр встречает ось другого тела; у двух цилиндров сначала ось a против b, при отказе — ось b против a.
    const Rod rodA = axisOf(a, coreA, b, coreB, within, false);
    if (coreB.coreRadius > 0) {
        const TouchResult result = onCylinder(rodA, coreA, b, coreB, to);
        if (result != TouchResult::Unknown || coreA.coreRadius == 0) return result;
    }
    if (coreA.coreRadius > 0) return onCylinder(axisOf(a, coreA, b, coreB, within, true), coreB, a, coreA, to);
    return onAxes(rodA, coreB, to);
}

} // namespace kp
