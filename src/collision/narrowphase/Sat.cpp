#include "Sat.h"

#include "WideHullAxes.h"
#include "SeparatingAxis.h"
#include "TransformedHull.h"
#include <math/StepMemory.h>

namespace kp {
namespace {

// Число, которое массив не заполняет при создании: строки
// таблиц пишет поиск, и только у рёбер, прошедших отсев.
struct Unset {
    Real value;
    Unset() {}
};

// Смешанные произведения рёбер одного тела с гранями другого — таблицами (sat::ArcSides, строки
// заполняет поиск — только у рёбер, прошедших отсев) и отметки этих рёбер: у CPU память есть, а
// формула та же, что у видеокарты, считающей их на месте. Таблица рёбра × грани у крупного
// многогранника — десятки килобайт; заполнять её нулями целиком стоило дороже самого поиска.
struct ArcTables {
    StepArray<Unset> ofA, ofB;
    StepArray<std::uint64_t> keptA, keptB;
    ArcTables(const TransformedView& A, const TransformedView& B)
        : ofA(size_t(A.shape.edgeCount) * size_t(B.shape.faceCount)),
          ofB(size_t(B.shape.edgeCount) * size_t(A.shape.faceCount)),
          keptA(size_t(A.shape.edgeCount + 63) / 64),
          keptB(size_t(B.shape.edgeCount + 63) / 64) {}
    sat::ArcSides sides(const TransformedView& of, const TransformedView& other, Real sign, StepArray<Unset>& table,
                        StepArray<std::uint64_t>& kept) {
        return {&of, &other, sign, reinterpret_cast<Real*>(table.data()), kept.data(), int(kept.size())};
    }
};

SeparatingAxis scanAxes(const TransformedHull& A, const TransformedHull& B, Real preference, Real& maximum,
                        SeparatingAxis* faceAxis = nullptr, Real distance = std::numeric_limits<Real>::infinity()) {
    ArcTables tables(A.view, B.view);
    return sat::scanAxes(A.view, B.view, preference, maximum,
                         tables.sides(A.view, B.view, -1, tables.ofA, tables.keptA),
                         tables.sides(B.view, A.view, 1, tables.ofB, tables.keptB),
                         std::numeric_limits<Real>::infinity(), faceAxis, distance);
}

} // namespace

SeparatingAxis findSeparatingAxis(const TransformedHull& A, const TransformedHull& B, Real preference) {
    Real maximum;
    return scanAxes(A, B, preference, maximum);
}

bool findContactAxis(const TransformedHull& A, const TransformedHull& B, Real margin, Real preference,
                     SeparatingAxis& response, SeparatingAxis* faceAxis, Real distance) {
    Real maximum;
    response = scanAxes(A, B, preference, maximum, faceAxis, distance);
    return maximum <= margin;
}

SeparatingAxis findFaceAxis(const TransformedHull& A, const TransformedHull& B, Real preference) {
    Real maximum;
    return sat::bestFaceInA(A.view, B.view, preference, sat::axisRoundoff(A.view, B.view), maximum);
}

SeparatingAxis findEdgeAbove(const TransformedHull& A, const TransformedHull& B, SeparatingAxis face, Real floor,
                             Real margin, const SeparatingAxisCache* prior) {
    Real maximum = face.separation;
    face.separation = floor;
    if (prior && prior->kind == SeparatingAxis::Kind::EdgePair && prior->valid() &&
        prior->featureA < A.view.shape.edgeCount && prior->featureB < B.view.shape.edgeCount) {
        SeparatingAxis held;
        if (sat::edgePairHolds(A.view, B.view, prior->featureA, prior->featureB, held) && held.separation > floor) {
            face = held;
            maximum = std::max(maximum, held.separation);
        }
        if (maximum > margin) return face;
    }
    ArcTables tables(A.view, B.view);
    const auto sidesA = tables.sides(A.view, B.view, -1, tables.ofA, tables.keptA);
    const auto sidesB = tables.sides(B.view, A.view, 1, tables.ofB, tables.keptB);
    return sat::bestEdgePair(A.view, B.view, face, 0, sat::axisRoundoff(A.view, B.view), maximum, sidesA, sidesB,
                             margin);
}

// Работа идёт в осях тела A (см. Transform::relative); в мир переводится только нормаль.
SeparatingAxis findSeparatingAxis(const ConvexHull& a, const Transform& poseA, const ConvexHull& b,
                                  const Transform& poseB, Real preference) {
    SeparatingAxis axis = findSeparatingAxis(TransformedHull(a, Transform{}), TransformedHull(b, poseA.relative(poseB)),
                                             preference);
    axis.normal = poseA.direction(axis.normal);
    return axis;
}

bool outerFaceAxis(const TransformedHull& A, const TransformedHull& B, SeparatingAxis& axis) {
    return sat::outerFaceAxis(A.view, B.view, axis);
}

} // namespace kp
