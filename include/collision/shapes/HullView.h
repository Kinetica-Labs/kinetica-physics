#pragma once
// Выпуклый многогранник простыми данными: массивы вершин, граней и рёбер одним куском, без
// указателей на кучу и виртуальных функций — такие можно держать и на видеокарте. Строит ConvexHull
// (viewOf); по ним считают SAT и отсечение граней (collision/narrowphase/SeparatingAxis.h).

#include <math/Vector3.h>

namespace kp {

// Ребро: вершины tail -> head (направление — как в обходе грани left), две грани, которым оно принадлежит.
struct HullEdge {
    int tail = 0, head = 0;
    int left = 0, right = 0;
};

// Грань одним куском: нормаль наружу, normal · x = offset, обход — loops[first … first + count) против
// часовой стрелки снаружи; internal — грань закрыта соседней частью того же составного тела.
struct HullFace {
    Vector3 normal;
    Real offset = 0;
    int first = 0, count = 0;
    bool internal = false;
};

// Многогранник простыми данными (ConvexHull::view).
struct HullView {
    const Vector3* vertices = nullptr;
    int vertexCount = 0;
    const HullFace* faces = nullptr;
    int faceCount = 0;
    const int* loops = nullptr;
    const HullEdge* edges = nullptr;
    int edgeCount = 0;
    int outerFace = -1; // ConvexHull::outerFace
    Real boundingRadius = 0;
};

} // namespace kp
