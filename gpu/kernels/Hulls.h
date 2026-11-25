#pragma once
// Многогранники на карте и ответ ядра hullContacts — простые данные, общие для ядра (Kernels.cu) и CPU. Раскладка
// сверяется ядром layout перед копированием байт в байт.

#include <collision/shapes/HullView.h>
#include <collision/shapes/Support.h>

#include <cstdint>

namespace kp::gpu {

// Наибольший многогранник, какой берёт ядро: рабочие массивы нити — постоянной ёмкости.
constexpr int kHullVertices = 16, kHullFaces = 16;

// Где грани, обходы и рёбра многогранника формы лежат в общих массивах; вершины — ShapeData::firstVertex.
struct HullRecord {
    int firstFace = 0, faceCount = 0, firstLoop = 0, firstEdge = 0, edgeCount = 0, outerFace = -1;
};

// Общие массивы форм на карте — одним аргументом ядра.
struct HullArrays {
    const ShapeData* shapes;
    const HullRecord* hulls; // по записи на форму; у формы — не многогранника — нули
    const Vector3* vertices;
    const HullFace* faces;
    const int* loops;
    const HullEdge* edges;
};

// Точки контакта пары, как ContactManifold у CPU, в массивах постоянной ёмкости. count больше kPoints — точки сверх
// ёмкости не записаны; −1 — многогранник больше kHullVertices или kHullFaces, пара не считалась.
struct HullContact {
    static constexpr int kPoints = 16;
    Vector3 normal;
    int count;
    bool faceOnB;
    Vector3 onA[kPoints], onB[kPoints];
    Real separation[kPoints];
    std::uint32_t id[kPoints];
};

} // namespace kp::gpu
