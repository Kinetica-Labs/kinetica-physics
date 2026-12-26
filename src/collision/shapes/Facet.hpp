#pragma once
// Треугольник рельефа (CompoundBodyBuilder::ground) в осях своей призмы, места — от её центра.
// Касание с призмой идёт только через него: стены под его сторонами отделяют её от соседних.
// Плоскости треугольника и трёх стен — одной пачкой: пара с телом считает их разом.

#include "collision/shapes/HullView.hpp"
#include "math/RealLanes.hpp"

namespace kp {

struct Facet {
    Lanes3 normal; // единичные, наружу призмы: треугольник и стены его сторон 0, 1, 2
    Lanes offset;  // normal · x = offset, м
    HullFace face; // треугольник гранью: обход — corner по порядку
    Vector3 corner[3];
    // Рельеф за стороной от вершины k к следующей: третья вершина соседнего треугольника — у
    // края рельефа точка под вершиной k — и её высота над плоскостью этого, м. Опора на
    // ребро настоящая, только если к телу рельеф за ним не поднимается (RoundPatch).
    Vector3 across[3];
    Real rise[3]{};
    Real thickness = 0, shortest = 0; // м: призмы; короткой стороны

    Facet(const HullFace& outer, const Vector3 (&corners)[3], const Vector3 (&beyond)[3], Real thickness);
    Vector3 wall(int side) const { return {normal.x[side + 1], normal.y[side + 1], normal.z[side + 1]}; }
    HullView view() const;
};

} // namespace kp
