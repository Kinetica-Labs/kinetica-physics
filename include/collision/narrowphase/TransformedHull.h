#pragma once
// Многогранник, перенесённый в общую систему координат: вершины и нормали граней уже повёрнуты. Хранит массивы сам
// (SmallVector), а view смотрит в них — по view считают разделяющая ось (HullCore.h, Sat.cpp) и построение точек контакта
// (HullVsHullAlgorithm.cpp). Не копируется: view указывает в свои же массивы.

#include <collision/narrowphase/HullCore.h>
#include <math/SmallVector.h>
#include <collision/shapes/ConvexHull.h>
#include <math/Transform.h>

#include <vector>

namespace kp {

struct TransformedHull {
    const ConvexHull& shape;
    SmallVector<Vector3, 32> vertices, normals; // у многогранника крупнее массив переезжает в кучу
    Vector3 centre;
    TransformedView view;

    TransformedHull(const ConvexHull& hull, const Transform& pose) : shape(hull), centre(pose.position) {
        vertices.resize(hull.vertices().size()), normals.resize(hull.faces().size());
        view = transformedView(viewOf(hull), pose, vertices.data(), normals.data());
    }
    TransformedHull(const TransformedHull&) = delete;
    TransformedHull& operator=(const TransformedHull&) = delete;
    // Самая далёкая вершина в направлении d.
    Vector3 support(Vector3 d) const { return view.support(d); }
    // Любая точка грани: её первая вершина.
    Vector3 pointOnFace(int face) const { return view.pointOnFace(face); }
    const std::vector<int>& loop(int face) const { return shape.faces()[size_t(face)].loop; }
};

} // namespace kp
