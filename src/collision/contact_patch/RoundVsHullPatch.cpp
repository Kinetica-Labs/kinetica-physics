// Круглое тело против оболочки — многогранника или треугольника рельефа. Берётся грань, над которой тело выше
// всего, и касание разбирается по форме тела: шар даёт точку под центром, капсула и цилиндр боком — линию, цилиндр
// торцом — круг (CapPatch). Если под телом нет самой грани, ближайшее место — ребро или вершина: у рельефа его
// ищут по сторонам треугольника, у многогранника спуском GJK (HullDescent).

#include "RoundVsHullPatch.hpp"
#include "HullRoundPair.hpp"
#include "CapPatch.hpp"
#include "HullDescent.hpp"
#include "RoundVsRoundPatch.hpp"
#include "collision/narrowphase/SegmentPair.hpp"
#include "collision/narrowphase/SolidCylinder.hpp"
#include "math/Tolerances.hpp"

#include <algorithm>
#include <limits>

namespace kp {
namespace {

// Круглое тело против одной оболочки. simplex — память спуска GJK от этой же пары в прошлом кадре.
struct RoundVsHull {
    const HullRoundPair& pair;
    const Within& within;
    const Contact* previous;
    SimplexCache& simplex;
    Contact& to;

    // Глубина ядра под гранью, м, до которой выход через эту грань ещё считается ближайшим; глубже ближайшим
    // может оказаться выход через другую.

    // Шару на бруске хватает ближайшей точки бруска. У призмы рельефа берётся её треугольник: отсев по плоскостям
    // призмы уже сделал collideOnFacet. У многогранника — грань, над которой тело выше всего.
    TouchResult run() const {
        if (pair.core.halfLength == 0 && pair.core.coreRadius == 0 && pair.hullPart.isBox()) {
            const TouchResult onBox = ballOnBox();
            if (onBox != TouchResult::Unknown) return onBox;
        }
        if (pair.facet) return onFace(pair.facet->face);
        return onFarthestFace();
    }

private:
    // Грань, от которой тело дальше всего: если даже до неё дальше запаса, пара не нужна. Касается тело грани, над
    // которой оно выше всего среди не закрытых соседом: закрытая — внутри неподвижного пола, а не его поверхность.
    TouchResult onFarthestFace() const {
        int farthest = 0, open = -1;
        Real most = -std::numeric_limits<Real>::infinity();
        Real mostOpen = most;
        for (int f = 0; f < pair.hull.faceCount; ++f) {
            const HullFace& face = pair.hull.faces[f];
            const Real gap = face.normal.dot(pair.roundCentre) - face.offset - pair.reach(face.normal);
            if (gap > most) {
                most = gap;
                farthest = f;
            }
            if (gap > mostOpen && !pair.hullPart.isFaceSealed(f)) {
                mostOpen = gap;
                open = f;
            }
        }
        if (within.excludes(most, pair.toWorldNormal(pair.hull.faces[farthest].normal))) return TouchResult::Apart;
        return open < 0 ? TouchResult::Apart : onFace(pair.hull.faces[open]);
    }

    // Касание с гранью по форме тела: шар, капсула, цилиндр боком или цилиндр торцом.
    TouchResult onFace(const HullFace& face) const {
        const PartCore& core = pair.core;
        const Vector3 n = face.normal;
        const Real height = n.dot(pair.roundCentre) - face.offset; // центр тела над плоскостью грани
        const Real lowest = height - pair.reach(n);                // зазор самого низкого места тела
        // Центр ниже плоскости треугольника рельефа: вытолкнуть тело может только треугольник над ним.
        if (pair.facet && height < 0) return TouchResult::Apart;
        if (core.halfLength == 0 && core.coreRadius == 0) return ball(face, lowest);
        if (!pair.facet && lowest + core.roundingRadius < -kShallowDepth) return TouchResult::Unknown;

        const Vector3 along = core.halfLength * pair.roundAxis;
        const Vector3 under = pair.roundCentre - core.roundingRadius * n;
        if (core.coreRadius == 0) return line(face, under, along, lowest);

        const Real axisCosine = n.dot(pair.roundAxis);
        const Real axisSine = sqrt(std::max(Real(0), 1 - axisCosine * axisCosine));
        // Кромка торца выше грани больше, чем на запас: цилиндр лежит боком, касание — по нижней линии.
        if (2 * core.coreRadius * axisSine > within.maxSeparation) {
            const Vector3 sideLine = under + (core.coreRadius / axisSine) * (axisCosine * pair.roundAxis - n);
            return line(face, sideLine, along, lowest);
        }
        if (CapPatch(pair, face, axisCosine, axisSine).collide(within, previous, to)) return TouchResult::Touching;
        return edgeOrVertex(face);
    }

    // Шар: если центр над гранью, точка прямо под ним.
    TouchResult ball(const HullFace& face, Real lowest) const {
        if (pair.isAbove(face, pair.roundCentre)) {
            pair.setNormal(to, face.normal);
            pair.addRoundPoint(to, pair.roundCentre - pair.core.roundingRadius * face.normal, face.normal, lowest, 0);
            return TouchResult::Touching;
        }
        return pair.facet ? ballOnTriangle(face) : descend(face);
    }

    // Линия касания капсулы или боковой поверхности цилиндра: lineCentre + s·along, |s| ≤ 1, — на поверхности.
    // Если самое низкое место линии над гранью почти так же низко, как само тело, то это касание гранью; то же,
    // если линию там режет сторона, за которой рельеф продолжается. Иначе ближайшее место — ребро или вершина.
    TouchResult line(const HullFace& face, Vector3 lineCentre, Vector3 along, Real lowest) const {
        const HullRoundPair::SegmentInterval span = pair.intervalAbove(face, lineCentre, along);
        if (span.empty()) return isHeldByNeighbours(face, lineCentre, along) ? TouchResult::Apart : edgeOrVertex(face);

        const auto height = [&](Real s) { return face.normal.dot(lineCentre + s * along) - face.offset; };
        const Real place[2] = {span.enter, span.leave};
        const Real gap[2] = {height(span.enter), height(span.leave)};
        const int lowEnd = gap[1] < gap[0];
        const int cut = lowEnd ? span.leaveSide : span.enterSide; // сторона, что режет линию у нижнего конца
        if (gap[lowEnd] > lowest + kContactDistance && !(cut >= 0 && pair.terrainContinuesPast(cut)))
            return edgeOrVertex(face);
        if (within.excludes(gap[lowEnd], pair.toWorldNormal(face.normal))) {
            within.separationBound = lowest;
            return TouchResult::Apart;
        }

        pair.setNormal(to, face.normal);
        // Точки — на концах части линии над гранью; если часть короче запаса, то одна, нижняя.
        const bool isShort = (place[1] - place[0]) * pair.core.halfLength <= kContactDistance;
        for (int k = 0; k < 2; ++k)
            if (gap[k] <= within.maxSeparation && (!isShort || k == lowEnd))
                pair.addRoundPoint(to, lineCentre + place[k] * along, face.normal, gap[k], std::uint32_t(k));
        return TouchResult::Touching;
    }

    // Линия не над треугольником рельефа, но у каждой его стороны она либо целиком внутри, либо рельеф за стороной
    // продолжается: линию держат соседи, этому треугольнику её не решать.
    bool isHeldByNeighbours(const HullFace& face, Vector3 lineCentre, Vector3 along) const {
        if (!pair.facet) return false;
        for (int k = 0; k < face.count; ++k) {
            const Vector3 outward = pair.wall(face, k);
            const bool isInside = outward.dot(lineCentre - pair.corner(face, k)) + abs(outward.dot(along)) <= 0;
            if (!isInside && !pair.terrainContinuesPast(k)) return false;
        }
        return true;
    }

    // Ближайшее место — ребро или вершина: у рельефа его ищут по сторонам треугольника, у многогранника спуском.
    TouchResult edgeOrVertex(const HullFace& face) const { return pair.facet ? overEdges(face) : descend(face); }

    // Ближайшие места стороны треугольника рельефа и ядра капсулы или цилиндра: place на стороне, а toCore —
    // от него к ядру; along — доля стороны от середины, −1…1.
    struct Edge {
        Vector3 place, toCore;
        Real along;
    };

    // Ближайшее место — сторона треугольника рельефа. У цилиндра скругления почти нет, и если он лёг на ребро,
    // ядро его пересекает: расстояние нуль, нормали нет. Тогда нормаль даёт ядро, ужатое на shrink, а зазор вдоль
    // неё считается по настоящему телу.
    TouchResult overEdges(const HullFace& face) const {
        int side = sideBeyondMost(face);
        const Edge edge = nearEdges(face, 0, side);
        if (edge.toCore.lengthSquare() > kCoincident * kCoincident || pair.core.coreRadius == 0)
            return touchAt(face, edge.place, edge.toCore);

        const Real shrink = std::min(kShallowDepth, std::min(pair.core.halfLength, pair.core.coreRadius) / 2);
        const Edge inner = nearEdges(face, shrink, side);
        const Real length = inner.toCore.length();
        if (!(length > kCoincident)) return TouchResult::Unknown;
        const Vector3 n = (1 / length) * inner.toCore;
        return touchPoint(face, inner.place, n, n.dot(pair.roundCentre - inner.place) - pair.reach(n));
    }

    // Сторона, за плоскостью которой центр тела дальше всего.
    int sideBeyondMost(const HullFace& face) const {
        int side = 0;
        Real most = -std::numeric_limits<Real>::infinity();
        for (int k = 0; k < face.count; ++k)
            if (const Real beyond = pair.wall(face, k).dot(pair.roundCentre - pair.corner(face, k)); beyond > most) {
                most = beyond;
                side = k;
            }
        return side;
    }

    // Ближайшая из сторон; side — с какой начать и какая вышла. Дальше искать незачем, если ядро уже достало
    // до стороны или третья вершина лежит за плоскостью, что проходит через ближайшее место поперёк toCore.
    Edge nearEdges(const HullFace& face, Real shrink, int& side) const {
        Edge best{};
        Real least = std::numeric_limits<Real>::infinity();
        for (int i = 0, firstSide = side, k = side; i < 3; ++i) {
            const Edge edge = nearEdge(face, k, shrink);
            if (const Real square = edge.toCore.lengthSquare(); square < least) {
                least = square;
                best = edge;
                side = k;
            }
            if (least <= kCoincident * kCoincident) break;
            if (edge.toCore.dot(pair.corner(face, (k + 2) % 3) - edge.place) <= 0) break;
            if (i == 0) {
                const int step = edge.along == -1 ? 2 : 1; // к соседней стороне у той вершины, где нашлось место
                k = (k + step) % 3;
            } else {
                k = 3 - firstSide - k; // оставшаяся сторона
            }
        }
        return best;
    }

    // Сторона k треугольника против ядра, ужатого на shrink.
    Edge nearEdge(const HullFace& face, int k, Real shrink) const {
        const PartCore& core = pair.core;
        const Vector3 half = Real(0.5) * (pair.corner(face, k + 1) - pair.corner(face, k));
        const Vector3 middle = pair.corner(face, k) + half;
        if (core.coreRadius > 0) {
            const SolidCylinder solid{pair.roundCentre, pair.roundAxis, core.halfLength - shrink,
                                      core.coreRadius - shrink};
            const Real s = solid.closestParameter(middle, half);
            const Vector3 place = middle + s * half;
            return {place, solid.closestPoint(place) - place, s};
        }
        const SegmentPair sideAndAxis(half, core.halfLength * pair.roundAxis, middle - pair.roundCentre);
        const Real s = sideAndAxis.closestParameter();
        return {middle + s * half, sideAndAxis.vectorToB(s), s};
    }

    // Шар и брусок: ближайшая точка бруска — центр шара, прижатый к его полуразмерам. Unknown — центр внутри.
    TouchResult ballOnBox() const {
        const Vector3 halfExtents = pair.hullPart.halfExtents;
        const Vector3 centre = pair.roundCentre;
        const auto pressed = [](Real x, Real most) { return std::min(most, std::max(-most, x)); };
        const Vector3 nearest{pressed(centre.x, halfExtents.x), pressed(centre.y, halfExtents.y),
                              pressed(centre.z, halfExtents.z)};
        return touchAt(pair.hull.faces[0], nearest, centre - nearest);
    }

    // Шар и треугольник рельефа, центр шара не над ним: ближайшая к центру точка треугольника.
    TouchResult ballOnTriangle(const HullFace& face) const {
        Real weight[3];
        const Vector3 corner[3] = {pair.corner(face, 0), pair.corner(face, 1), pair.corner(face, 2)};
        gjk::closestOnTriangle(corner[0] - pair.roundCentre, corner[1] - pair.roundCentre, corner[2] - pair.roundCentre,
                               weight[0], weight[1], weight[2]);
        const Vector3 nearest = weight[0] * corner[0] + weight[1] * corner[1] + weight[2] * corner[2];
        return touchAt(face, nearest, pair.roundCentre - nearest);
    }

    // Спуск GJK в осях оболочки: ближайшие места её ребра или вершины и ядра тела.
    TouchResult descend(const HullFace& face) const {
        HullDescent descent(pair);
        if (!descent.run(previous, simplex, within.maxSeparation + pair.core.roundingRadius))
            return TouchResult::Unknown;
        if (descent.isBeyondLimit()) {
            within.separationBound = descent.distance() - pair.core.roundingRadius;
            return TouchResult::Apart;
        }
        return touchAt(face, descent.closestOnHull(), descent.separationVector());
    }

    // Касание в точке p оболочки, когда toCore — от p до ближайшей точки ядра; зазор — за вычетом скругления.
    TouchResult touchAt(const HullFace& face, Vector3 p, Vector3 toCore) const {
        const Real length = toCore.length();
        if (!(length > kCoincident)) return TouchResult::Unknown;
        return touchPoint(face, p, (1 / length) * toCore, length - pair.core.roundingRadius);
    }

    // Одна точка: p на оболочке, n — от неё к телу, gap — зазор вдоль n.
    TouchResult touchPoint(const HullFace& face, Vector3 p, Vector3 n, Real gap) const {
        if (within.excludes(gap, pair.toWorldNormal(n)) || !pair.isNearestOnTerrain(face, p, n) ||
            pair.isOnSealedFace(p, n))
            return TouchResult::Apart;
        pair.setNormal(to, n);
        pair.addRoundPoint(to, p + gap * n, n, gap, 0);
        return TouchResult::Touching;
    }
};

} // namespace

TouchResult collideRound(const PlacedPart& a, const PartCore& coreA, const PlacedPart& b, const PartCore& coreB,
                         const Within& within, const Contact* previous, SimplexCache& simplex, Contact& to) {
    if (coreA.hull && coreB.hull) return TouchResult::Unknown;

    const bool hullIsB = !coreA.hull;
    const PlacedPart& hullPart = hullIsB ? b : a;
    const PlacedPart& roundPart = hullIsB ? a : b;
    const PartCore& hullCore = hullIsB ? coreB : coreA;
    const PartCore& roundCore = hullIsB ? coreA : coreB;

    // Зазор между охватывающими шарами — нижняя граница зазора тел; у призмы рельефа шар слишком велик.
    const Real sphereGap = hullCore.facet ? Real(0)
                                          : (b.centre - a.centre).length() - a.boundingRadius - b.boundingRadius;
    if (sphereGap > within.maxSeparation) {
        within.separationBound = sphereGap;
        return TouchResult::Apart;
    }
    if (!hullCore.hull) return collideTwoRounds(a, coreA, b, coreB, within, to);
    if (hullCore.roundingRadius > 0) return TouchResult::Unknown; // у скруглённой оболочки формул нет

    const HullRoundPair pair(hullPart, hullCore, roundPart, roundCore, hullIsB);
    return RoundVsHull{pair, within, previous, simplex, to}.run();
}

} // namespace kp
