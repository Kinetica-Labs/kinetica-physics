#pragma once
// Формы тел простыми данными для карты: у каждой формы одна запись ShapeData (в порядке первого появления у тел),
// вершины многогранников — в общем массиве. Порядок не зависит от адресов форм.

#include <body/Body.h>
#include <collision/shapes/Support.h>

#include <vector>

namespace kp::gpu {

struct ShapeTable {
    std::vector<ShapeData> shapes;
    std::vector<Vector3> vertices;
    std::vector<int> shapeOf; // номер формы тела; −1 — тело без формы

    static ShapeTable of(const std::vector<Body>& bodies);
};

} // namespace kp::gpu
