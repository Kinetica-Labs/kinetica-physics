#pragma once
// Сочленения массового режима на карте (kernels/JointKernels.cu): записи сочленений подряд по цветам и запуск их фаз, список
// тел с сочленениями (их острова — большие) и ключи соединённых пар тел (такие пары не сталкиваются). Топология сочленений
// не меняется, поэтому раскраска делается один раз на процессоре: порядок — по номерам сочленений, от потоков не зависит.

#include "CubeSystem.h"

#include <cstdint>

namespace kp::gpu {

class CubeJoints {
public:
    // joints — в номерах тел сцены и мировых осях при позах bodies; order — место тела сцены среди тел на карте; dynamic —
    // подвижных тел (их номера на карте меньше).
    CubeJoints(const Device& device, const std::vector<CubeSystem::Joint>& joints, const std::vector<Body>& bodies, const std::vector<int>& order, int dynamic);
    // Фаза всех сочленений, цвет за цветом: 0 — тёплый старт, 1 — решение с мягкостью soft (biasRate, massScale, impulseScale),
    // 2 — расслабление. rigid — аргумент ядра с массивами тел (RigidArrays).
    void solve(void* rigid, int phase, const float* soft);
    // Острова тел с сочленениями — большие: вызывается, когда пары островов сосчитаны, до признака малого острова.
    void pinIslands(void* parent, void* touched, void* pairsIn, int limit);
    // Ключи соединённых пар тел по возрастанию (RigidArrays::joined) и их число: поиск пар такие тела пропускает.
    const long long* joined() const { return joined_.pointer(); }
    int joinedCount() const { return pairs_; }

private:
    const Device& device_;
    Function solve_, pin_;
    DeviceArray<std::uint8_t> records_;
    DeviceArray<int> jointed_;
    DeviceArray<long long> joined_;
    std::vector<int> colorStart_, colorCount_;
    int bodies_ = 0, pairs_ = 0;
};

} // namespace kp::gpu
