#pragma once
// Многогранник, перенесённый в общую систему координат: вершины и нормали граней уже повёрнуты. Хранит
// массивы сам (SmallVector), а view смотрит в них — по view считают разделяющая ось (SeparatingAxis.hpp, Sat.cpp)
// и точки контакта (HullClip.hpp). Не копируется: view указывает в свои же массивы.

#include "SeparatingAxis.hpp"
#include "memory/SmallVector.hpp"
#include "collision/shapes/ConvexHull.hpp"
#include "math/Transform.hpp"

namespace kp {

struct TransformedHull {
    SmallVector<Vector3, 32> vertices, normals; // у многогранника крупнее массив переезжает в кучу
    TransformedView view;

    TransformedHull(const ConvexHull& hull, const Transform& pose) {
        vertices.resize(hull.vertices().size());
        normals.resize(hull.faces().size());
        view = transformedView(viewOf(hull), pose, vertices.data(), normals.data());
    }
    // Многогранник в своих осях: вершины — его же массив, переносится одни нормали (localView). Числа те же,
    // что у pose = {}, кроме знака нулевой координаты; поиск работает в осях тела A, и это его оболочка.
    explicit TransformedHull(const ConvexHull& hull) {
        normals.resize(hull.faces().size());
        view = localView(viewOf(hull), normals.data());
    }
    TransformedHull(const TransformedHull&) = delete;
    TransformedHull& operator=(const TransformedHull&) = delete;
};

} // namespace kp
