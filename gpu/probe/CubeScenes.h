#pragma once
// Сцены массового режима M2 — общие для прибора gpu-cubes и окна gpu-show: дождь кубов в ящик, одна колонна, пирамида
// сравнения с Box3D. Сдвиг кубов вбок — KP_JITTER_MM (по умолчанию 5 мм).

#include "CubeSystem.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <vector>

namespace kp::gpu::scenes {

struct Scene {
    std::vector<CubeSystem::Box> boxes;
    CubeSystem::Settings settings;
    size_t cubes = 0;
};

inline CubeSystem::Box boxOf(float hx, float hy, float hz, float x, float y, float z, float density) {
    CubeSystem::Box box;
    box.half[0] = hx, box.half[1] = hy, box.half[2] = hz, box.position[0] = x, box.position[1] = y, box.position[2] = z, box.density = density;
    return box;
}

// Сдвиг куба i вбок, м: от −jitter до jitter, повторяемо.
inline float jitterOf(int i) {
    const char* mm = std::getenv("KP_JITTER_MM");
    return (mm ? float(std::atof(mm)) : 5.0f) / 5000 * float(i % 11 * 7919 % 11 - 5); // = i · 7919 mod 11 без переполнения int
}

// Дождь: кубы с ребром 10 см решёткой падают в ящик — пол и четыре стенки толщиной 0,5 м.
inline Scene rain(int count, int layers) {
    Scene scene;
    const int side = int(std::ceil(std::sqrt(double(count) / layers)));
    const float pitch = 0.13f, half = pitch * float(side) / 2 + 0.5f, height = 0.2f + pitch * float(count / (side * side) + 2), wall = 0.25f;
    for (int i = 0; i < count; ++i) {
        const int x = i % side, z = i / side % side, y = i / (side * side);
        const float jitter = jitterOf(i);
        scene.boxes.push_back(boxOf(0.05f, 0.05f, 0.05f, pitch * float(x - side / 2) + jitter, 0.06f + pitch * float(y), pitch * float(z - side / 2) - jitter, 1000));
    }
    scene.cubes = scene.boxes.size();
    scene.boxes.push_back(boxOf(half + 2 * wall, wall, half + 2 * wall, 0, -wall, 0, 0));
    for (const float sign : {-1.0f, 1.0f})
        scene.boxes.push_back(boxOf(wall, height / 2, half, sign * (half + wall), height / 2, 0, 0)), scene.boxes.push_back(boxOf(half, height / 2, wall, 0, height / 2, sign * (half + wall), 0));
    return scene;
}

// Колонна дождя без соседей: count кубов с ребром 10 см через 3 см друг над другом, со сдвигами вбок, как у дождя.
inline Scene column(int count) {
    Scene scene;
    for (int i = 0; i < count; ++i) scene.boxes.push_back(boxOf(0.05f, 0.05f, 0.05f, jitterOf(i), 0.06f + 0.13f * float(i), -jitterOf(i), 1000));
    scene.cubes = scene.boxes.size();
    scene.boxes.push_back(boxOf(2, 0.25f, 2, 0, -0.25f, 0, 0));
    return scene;
}

// Пирамида pyramid3d сравнения с Box3D (validation/engines/common.h): кубы с ребром 40 см, каждый лежит на четырёх нижних,
// трение 0,5 — как у Box3D в сравнении.
inline Scene pyramid(int side) {
    Scene scene;
    const float edge = 0.4f, reach = std::max(5.0f, edge * float(side) / 2 + 1);
    for (int level = 0; level < side; ++level)
        for (int i = 0; i < side - level; ++i)
            for (int k = 0; k < side - level; ++k) {
                const float middle = float(side - level - 1) / 2;
                scene.boxes.push_back(boxOf(edge / 2, edge / 2, edge / 2, edge * (float(i) - middle), edge / 2 + edge * float(level), edge * (float(k) - middle), 1000));
            }
    scene.cubes = scene.boxes.size();
    scene.boxes.push_back(boxOf(reach, 0.5f, reach, 0, -0.5f, 0, 0));
    for (CubeSystem::Box& box : scene.boxes) box.friction = 0.5f;
    return scene;
}

} // namespace kp::gpu::scenes
