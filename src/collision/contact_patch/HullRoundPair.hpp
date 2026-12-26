#pragma once
// Пара «оболочка и круглое тело» (шар, капсула, цилиндр) в осях оболочки, места — от её центра, м. Оболочка —
// многогранник или треугольник рельефа (Facet). Здесь всё, что RoundVsHullPatch и CapPatch спрашивают о паре: где
// грань и её стороны, докуда тело достаёт вниз, какая часть отрезка лежит над гранью — и запись нормали и точек.
// Над каждой стороной грани стоит стена — плоскость поперёк грани; над гранью — значит внутри всех её стен.

#include "PatchPoint.hpp"
#include "collision/shapes/ConvexHull.hpp"
#include "collision/shapes/Facet.hpp"

#include <algorithm>

namespace kp {

struct HullRoundPair {
    const PlacedPart &hullPart, &roundPart;
    const PartCore& core; // круглого тела: полудлина оси, радиус цилиндра, скругление
    HullView hull;
    const Facet* facet;  // у призмы рельефа — её треугольник; он же и есть hull
    bool hullIsB;        // оболочка — тело b
    Vector3 roundCentre; // центр круглого тела в осях оболочки, м
    Vector3 roundAxis;   // его единичная ось: вдоль капсулы и цилиндра

    HullRoundPair(const PlacedPart& hullPlaced, const PartCore& hullCore, const PlacedPart& roundPlaced,
                  const PartCore& roundCore, bool hullIsSecond)
        : hullPart(hullPlaced),
          roundPart(roundPlaced),
          core(roundCore),
          hull(hullCore.facet ? hullCore.facet->view() : viewOf(*hullCore.hull)),
          facet(hullCore.facet),
          hullIsB(hullIsSecond),
          roundCentre(toHullAxes(roundPlaced.centre - hullPlaced.centre)),
          roundAxis(toHullAxes(roundPlaced.axes[1])) {}

    Vector3 toHullAxes(Vector3 v) const {
        return {hullPart.axes[0].dot(v), hullPart.axes[1].dot(v), hullPart.axes[2].dot(v)};
    }
    // Нормаль n в осях оболочки, от неё к телу, — в мировых осях, от тела a к телу b.
    Vector3 toWorldNormal(Vector3 n) const { return (hullIsB ? Real(-1) : Real(1)) * toWorldAxes(n); }

    // Вершина k грани по обходу; k = count — снова первая.
    Vector3 corner(const HullFace& face, int k) const {
        return hull.vertices[hull.loops[face.first + (k == face.count ? 0 : k)]];
    }
    // Нормаль наружу грани через её сторону k, вдоль плоскости грани. У треугольника рельефа единичная,
    // у прочих граней длиной со сторону.
    Vector3 wall(const HullFace& face, int k) const {
        return facet ? facet->wall(k) : (corner(face, k + 1) - corner(face, k)).cross(face.normal);
    }
    // Докуда тело достаёт от своего центра вдоль −n, м.
    Real reach(Vector3 n) const {
        const Real axisCosine = n.dot(roundAxis);
        return core.halfLength * abs(axisCosine) + core.roundingRadius +
               (core.coreRadius > 0 ? core.coreRadius * sqrt(std::max(Real(0), 1 - axisCosine * axisCosine)) : 0);
    }

    // Место at лежит над гранью, то есть внутри стен над всеми её сторонами. Сторона skip не в счёт: at на ней.
    bool isAbove(const HullFace& face, Vector3 at, int skip = -1) const {
        for (int k = 0; k < face.count; ++k) {
            if (k == skip) continue;
            const Vector3 outward = wall(face, k);
            if (outward.dot(at - corner(face, k)) > seamTolerance(outward)) return false;
        }
        return true;
    }

    // Часть отрезка, что лежит над гранью: доли enter и leave — где отрезок входит и выходит, enterSide и
    // leaveSide — стороны грани, которые его там режут. Сторона −1 — его там не режет никто: это конец отрезка.
    struct SegmentInterval {
        Real enter = -1, leave = 1;
        int enterSide = -1, leaveSide = -1;
        bool empty() const { return !(enter <= leave); }
    };
    // Отрезок — at + s·along, −1 ≤ s ≤ 1.
    SegmentInterval intervalAbove(const HullFace& face, Vector3 at, Vector3 along) const {
        SegmentInterval span;
        for (int k = 0; k < face.count; ++k) {
            const Vector3 outward = wall(face, k);
            const Real outside = outward.dot(at - corner(face, k)) - seamTolerance(outward); // > 0: середина за стеной
            const Real outwardSpeed = outward.dot(along);
            if (outwardSpeed == 0) {
                if (outside > 0) {   // отрезок идёт вдоль стены и снаружи: над гранью его нет
                    span.leave = -2; // меньше любого enter: промежуток пуст
                    span.leaveSide = k;
                    return span;
                }
                continue;
            }
            const Real crossing = -outside / outwardSpeed;
            if (outwardSpeed > 0 && crossing < span.leave) {
                span.leave = crossing;
                span.leaveSide = k;
            }
            if (outwardSpeed < 0 && crossing > span.enter) {
                span.enter = crossing;
                span.enterSide = k;
            }
        }
        return span;
    }

    // Рельеф за стороной k не уходит вниз от плоскости треугольника, поэтому тело, перешедшее за сторону,
    // опирается уже на соседа.
    bool terrainContinuesPast(int k) const { return facet && facet->rise[k] > -kSeam; }
    // Опора p на стороне треугольника настоящая, если рельеф за этой стороной не поднимается выше p вдоль n —
    // от рельефа к телу: тогда p ближайшее к телу место всего рельефа, а не только этого треугольника.
    bool isNearestOnTerrain(const HullFace& face, Vector3 p, Vector3 n) const {
        if (!facet) return true;
        for (int k = 0; k < 3; ++k)
            if (facet->wall(k).dot(p - corner(face, k)) > -kSeam && n.dot(facet->across[k] - p) > kSeam) return false;
        return true;
    }

    // Касание в точке p оболочки с нормалью n лежит на закрытой грани бруска (SealedFaces.hpp) и смотрит от неё: это
    // тень шва — на сплошном полу такой стены нет, и тело, что идёт по полу, в неё не упирается.
    bool isOnSealedFace(Vector3 p, Vector3 n) const {
        for (int f = 0; hullPart.sealed != 0 && f < 6; ++f) {
            if (!hullPart.isFaceSealed(f)) continue;
            const HullFace& face = hull.faces[f];
            if (face.normal.dot(n) > kSeam && face.normal.dot(p) - face.offset >= -kSeam) return true;
        }
        return false;
    }

    // Записывает точку: p — на поверхности круглого тела, gap — зазор до оболочки вдоль n. В касание она
    // входит серединой между поверхностями.
    void addRoundPoint(Contact& to, Vector3 p, Vector3 n, Real gap, std::uint32_t id) const {
        const Vector3 middle = toWorldAxes(p - Real(0.5) * gap * n);
        addPoint(to, hullIsB ? roundPart : hullPart, hullIsB ? hullPart : roundPart,
                 hullIsB ? middle + (hullPart.centre - roundPart.centre) : middle, gap, id);
    }
    // Записывает нормаль n касания. Точка не катится (pinned) по плоской грани оболочки и по торцу стоящего
    // цилиндра; по шару, капсуле и боку цилиндра катится.
    void setNormal(Contact& to, Vector3 n) const {
        to.normal = toFloat(toWorldNormal(n));
        (hullIsB ? to.pinnedB : to.pinnedA) = true;
        (hullIsB ? to.pinnedA : to.pinnedB) = core.coreRadius > 0 && abs(roundAxis.dot(n)) > kStandsOnCap;
    }

private:
    Vector3 toWorldAxes(Vector3 v) const {
        return v.x * hullPart.axes[0] + v.y * hullPart.axes[1] + v.z * hullPart.axes[2];
    }

    // Допуск, м: место ровно на стороне грани считается над ней, иначе на плоском стыке двух граней
    // его не взяла бы ни одна из них.
    static constexpr Real kSeam = Real(1e-6);
    // Косинус угла между осью цилиндра и нормалью (около 45°), выше которого цилиндр стоит торцом.
    static constexpr Real kStandsOnCap = Real(0.7);
    static Real seamTolerance(Vector3 outward) { return kSeam * (abs(outward.x) + abs(outward.y) + abs(outward.z)); }
};

} // namespace kp
