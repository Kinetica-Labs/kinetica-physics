#pragma once
// Массовый режим M2 (research/gpu.md): тела и постоянные кадра на карте. Общий для ядер (CubeKernels.cu) и CPU
// (CubeSystem.cpp). RigidArrays — только указатели и целые: раскладка одна у модулей double и float. CubeConstants
// содержит Real: у CPU его зеркало во float — CubeSystem.cpp, раскладку сверяет ядро cubeLayout.

#include <math/Quaternion.h>

namespace kp::gpu {

// Обратный тензор инерции в мировых осях кадра: R diag(d) Rᵀ = Σ d_k c_k c_kᵀ (c_k — столбцы R); шесть чисел
// симметричной матрицы.
struct WorldInertia {
    Real xx = 0, yy = 0, zz = 0, xy = 0, xz = 0, yz = 0;
    Vector3 times(Vector3 v) const { return {xx * v.x + xy * v.y + xz * v.z, xy * v.x + yy * v.y + yz * v.z, xz * v.x + yz * v.y + zz * v.z}; }
};

// R diag(d) Rᵀ при повороте q: d — диагональ в осях тела (инерция или обратная инерция).
inline WorldInertia worldInertiaOf(Quaternion q, Vector3 d) {
    const Vector3 axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const Real weights[3] = {d.x, d.y, d.z};
    WorldInertia m;
    for (int k = 0; k < 3; ++k) {
        const Vector3 c = q.rotate(axes[k]);
        const Real weight = weights[k];
        m.xx += weight * c.x * c.x, m.yy += weight * c.y * c.y, m.zz += weight * c.z * c.z;
        m.xy += weight * c.x * c.y, m.xz += weight * c.x * c.z, m.yz += weight * c.y * c.z;
    }
    return m;
}

// Тело для решателя одной записью (Box3D b3BodyState): скорости, сдвиг и поворот с начала кадра, обратные масса и инерция в
// мировых осях кадра. Решатель читает её целиком; поза тела меняется один раз — в конце кадра (cubeFrameEnd).
struct SolverState {
    Vector3 velocity, spin;
    Vector3 shift;
    Quaternion turn;
    Real inverseMass = 0;
    WorldInertia inverseInertia;
};

// Тела массивами: [0, dynamic) — подвижные, [dynamic, count) — неподвижные (пол, стенки).
struct RigidArrays {
    Vector3* position;              // поза в начале кадра; меняется в его конце
    Quaternion* orientation;
    SolverState* state;
    const Real* inverseMass;        // у неподвижных — 0
    const Vector3* inverseInertia;  // диагональ в осях тела; у неподвижных — 0
    const Vector3* halfExtent;      // полуразмеры бруска
    const Real *friction, *restitution; // материал тела: у пары — как у Box3D, √(μA μB) и max(eA, eB)
    Vector3* extent;                // полуразмеры мирового бруска тела (AABB) с половиной запаса, кадр
    const int* shapeOf;             // номер формы в HullArrays
    int dynamic, count;
};

// Постоянные кадра: сетка по центрам тел и запасы контакта.
struct CubeConstants {
    Vector3 lower;      // нижний угол сетки, м
    Real cell;          // ребро ячейки: два наибольших охватывающих радиуса и запас — пары только в соседних ячейках
    int nx, ny, nz;
    Real maxMargin;     // наибольший запас поиска точек, м
    Real speculative;   // запас поиска точек у неподвижной пары, м; к нему — путь сближения за кадр. Он же τ центра трения
    Real touching;      // полоса касания (kContactDistance)
    Real boundary;      // допуск границы грани (kOnBoundary)
    Real recycle;       // площадка пары переносится без поиска, пока точки сдвинулись меньше этого (soft.recycleDistance на CPU)
    int carry;          // 1 — импульсы прошлого кадра в тёплый старт; 0 — без них (режим для сравнения)
};

} // namespace kp::gpu
