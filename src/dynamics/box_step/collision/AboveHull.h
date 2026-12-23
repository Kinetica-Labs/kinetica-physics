#pragma once
// Круглое тело в осях оболочки, места — от её центра (RoundPatch).

#include "PatchPoint.h"
#include <collision/shapes/ConvexHull.h>
#include <collision/shapes/Facet.h>

#include <algorithm>

namespace kp::boxstep {

struct AboveHull {
    const PlacedPart &ground, &body;
    const PartCore& core;
    HullView hull;
    const Facet* facet; // у призмы рельефа — её треугольник: он и есть hull
    bool onB;           // оболочка — тело b
    Vector3 centre, axis;

    AboveHull(const PlacedPart& of, const PartCore& shape, const PlacedPart& round, const PartCore& form, bool second)
        : ground(of), body(round), core(form), hull(shape.facet ? shape.facet->view() : viewOf(*shape.hull)), facet(shape.facet), onB(second),
          centre(inward(round.centre - of.centre)), axis(inward(round.axes[1])) {}

    Vector3 inward(Vector3 v) const { return {ground.axes[0].dot(v), ground.axes[1].dot(v), ground.axes[2].dot(v)}; }
    Vector3 outward(Vector3 v) const { return v.x * ground.axes[0] + v.y * ground.axes[1] + v.z * ground.axes[2]; }
    Vector3 fromA(Vector3 n) const { return (onB ? Real(-1) : Real(1)) * outward(n); }
    Vector3 corner(const HullFace& face, int k) const { return hull.vertices[hull.loops[face.first + (k == face.count ? 0 : k)]]; }
    // Наружу грани через её сторону k: у треугольника рельефа — единичная, у прочих — длиной со сторону.
    Vector3 side(const HullFace& face, int k) const { return facet ? facet->wall(k) : (corner(face, k + 1) - corner(face, k)).cross(face.normal); }
    // Ниже своего центра вдоль −n тело достаёт на столько, м.
    Real reach(Vector3 n) const
    {
        const Real slant = n.dot(axis);
        return core.half * abs(slant) + core.skin + (core.rim > 0 ? core.rim * sqrt(std::max(Real(0), 1 - slant * slant)) : 0);
    }

    // Часть отрезка, что над гранью: доли от from до till и стороны, которые его там режут; −1 — это его конец.
    struct Span {
        Real from = -1, till = 1;
        int cutFrom = -1, cutTill = -1;
        bool empty() const { return !(from <= till); }
    };
    // Отрезок — at + s·along, −1 ≤ s ≤ 1.
    Span over(const HullFace& face, Vector3 at, Vector3 along) const
    {
        Span span;
        for (int k = 0; k < face.count; ++k) {
            const Vector3 out = side(face, k);
            const Real start = out.dot(at - corner(face, k)) - loose(out), slope = out.dot(along);
            if (slope == 0) {
                if (start > 0) return span.till = -2, span.cutTill = k, span;
                continue;
            }
            const Real place = -start / slope;
            if (slope > 0 && place < span.till) span.till = place, span.cutTill = k;
            if (slope < 0 && place > span.from) span.from = place, span.cutFrom = k;
        }
        return span;
    }
    // Место at — над гранью; сторона skip не в счёт: at лежит на ней.
    bool holds(const HullFace& face, Vector3 at, int skip = -1) const
    {
        for (int k = 0; k < face.count; ++k)
            if (const Vector3 out = side(face, k); k != skip && out.dot(at - corner(face, k)) > loose(out)) return false;
        return true;
    }

    // Рельеф за стороной k не ниже плоскости треугольника: тело, ушедшее за неё, держит уже соседний.
    bool continued(int k) const { return facet && facet->rise[k] > -kSeam; }
    // Опора p на границе наружной грани с нормалью n к телу — самое близкое к телу место рельефа, а не только этого треугольника.
    bool nearest(const HullFace& face, Vector3 p, Vector3 n) const
    {
        for (int k = 0; facet && k < 3; ++k)
            if (facet->wall(k).dot(p - corner(face, k)) > -kSeam && n.dot(facet->across[k] - p) > kSeam) return false;
        return true;
    }

    // Точка поверхности круглого тела p с зазором gap вдоль n.
    void add(Contact& to, Vector3 p, Vector3 n, Real gap, std::uint32_t id) const
    {
        const Vector3 middle = outward(p - Real(0.5) * gap * n);
        addPoint(to, onB ? body : ground, onB ? ground : body, onB ? middle + (ground.centre - body.centre) : middle, gap, id);
    }
    void face(Contact& to, Vector3 n) const
    {
        to.normal = narrow(fromA(n)), (onB ? to.pinnedB : to.pinnedA) = true;
        (onB ? to.pinnedA : to.pinnedB) = core.rim > 0 && abs(axis.dot(n)) > Real(0.7); // торцом стоит, боком катится
    }

private:
    static constexpr Real kSeam = Real(1e-6); // м: стык плоский, а место на стороне грани — над ней: иначе ровно на стыке его не взял бы никто
    static Real loose(Vector3 out) { return kSeam * (abs(out.x) + abs(out.y) + abs(out.z)); }
};

} // namespace kp::boxstep
