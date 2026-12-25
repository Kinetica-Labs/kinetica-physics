#pragma once
// Формы тел простыми данными для карты: у каждой формы одна запись ShapeData (в порядке первого появления у тел) и
// запись HullRecord; вершины, грани, обходы и рёбра многогранников — в общих массивах. Порядок не зависит от адресов форм.

#include "kernels/Hulls.h"

#include <body/Body.h>

#include <vector>

namespace kp::gpu {

struct ShapeTable {
    std::vector<ShapeData> shapes;
    std::vector<HullRecord> hulls; // по записи на форму
    std::vector<Vector3> vertices;
    std::vector<HullFace> faces;
    std::vector<int> loops;
    std::vector<HullEdge> edges;
    std::vector<int> shapeOf; // номер формы тела; −1 — тело без формы

    static ShapeTable of(const std::vector<Body>& bodies);
};

} // namespace kp::gpu
