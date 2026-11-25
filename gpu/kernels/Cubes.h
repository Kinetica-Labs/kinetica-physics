#pragma once
// Массовый режим M2 (research/gpu.md): тела и постоянные кадра на карте. Общий для ядер (CubeKernels.cu) и CPU
// (CubeSystem.cpp). RigidArrays — только указатели и целые: раскладка одна у модулей double и float. CubeConstants
// содержит Real: у CPU его зеркало во float — CubeSystem.cpp, раскладку сверяет ядро cubeLayout.

#include <math/Quaternion.h>

namespace kp::gpu {

// Тела массивами: [0, dynamic) — подвижные, [dynamic, count) — неподвижные (пол, стенки).
struct RigidArrays {
    Vector3* position;
    Quaternion* orientation;
    Vector3* velocity;
    Vector3* spin;
    Vector3* framePosition;         // поза в начале кадра: от неё считаются сдвиги подшагов
    Quaternion* frameOrientation;
    const Real* inverseMass;        // у неподвижных — 0
    const Vector3* inverseInertia;  // диагональ в осях тела; у неподвижных — 0
    const Vector3* halfExtent;      // полуразмеры бруска
    Vector3* extent;                // полуразмеры мирового бруска тела (AABB) с половиной наибольшего запаса, кадр
    const int* shapeOf;             // номер формы в HullArrays
    int dynamic, count;
};

// Постоянные кадра: сетка по центрам тел и запасы контакта.
struct CubeConstants {
    Vector3 lower;      // нижний угол сетки, м
    Real cell;          // ребро ячейки: два охватывающих радиуса и наибольший запас — пары только в соседних ячейках
    int nx, ny, nz;
    Real radius;        // охватывающий радиус тела, м
    Real maxMargin;     // наибольший запас поиска точек, м
    Real speculative;   // запас поиска точек у неподвижной пары, м; к нему — путь сближения за кадр
    Real friction;
    Real touching;      // полоса касания (kContactDistance)
    Real boundary;      // допуск границы грани (kOnBoundary)
};

} // namespace kp::gpu
