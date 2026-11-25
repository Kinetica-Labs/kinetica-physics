#include <collision/narrowphase/Sat.h>

#include <collision/narrowphase/HullCore.h>
#include <collision/narrowphase/TransformedHull.h>
#include <math/StepMemory.h>

namespace kp {
namespace {

// Смешанные произведения рёбер одного тела с гранями другого — таблицами (sat::ArcSides): у CPU память есть, а
// формула та же, что у видеокарты, считающей их на месте.
struct ArcTables {
    StepArray<Real> ofA, ofB;
    ArcTables(const TransformedView& A, const TransformedView& B)
        : ofA(size_t(A.shape.edgeCount) * size_t(B.shape.faceCount)), ofB(size_t(B.shape.edgeCount) * size_t(A.shape.faceCount)) {
        sat::fillArcSides(A, B, -1, ofA.data()), sat::fillArcSides(B, A, 1, ofB.data());
    }
};

SeparatingAxis scanAxes(const TransformedHull& A, const TransformedHull& B, Real preference, Real& maximum) {
    const ArcTables tables(A.view, B.view);
    return sat::scanAxes(A.view, B.view, preference, maximum, {&A.view, &B.view, -1, tables.ofA.data()}, {&B.view, &A.view, 1, tables.ofB.data()});
}

} // namespace

SeparatingAxis findSeparatingAxis(const TransformedHull& A, const TransformedHull& B, Real preference) {
    Real maximum;
    return scanAxes(A, B, preference, maximum);
}

bool findContactAxis(const TransformedHull& A, const TransformedHull& B, Real margin, Real preference, SeparatingAxis& response) {
    Real maximum;
    response = scanAxes(A, B, preference, maximum);
    return maximum <= margin;
}

SeparatingAxis findFaceAxis(const TransformedHull& A, const TransformedHull& B, Real preference) {
    Real maximum;
    return sat::bestFaceInA(A.view, B.view, preference, sat::axisRoundoff(A.view, B.view), maximum);
}

// Работа идёт в осях тела A (см. Transform::relative); в мир переводится только нормаль.
SeparatingAxis findSeparatingAxis(const ConvexHull& a, const Transform& poseA, const ConvexHull& b, const Transform& poseB, Real preference) {
    SeparatingAxis axis = findSeparatingAxis(TransformedHull(a, Transform{}), TransformedHull(b, poseA.relative(poseB)), preference);
    axis.normal = poseA.direction(axis.normal);
    return axis;
}

bool outerFaceAxis(const TransformedHull& A, const TransformedHull& B, SeparatingAxis& axis) { return sat::outerFaceAxis(A.view, B.view, axis); }

} // namespace kp
