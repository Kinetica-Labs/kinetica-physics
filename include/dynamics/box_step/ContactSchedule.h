#pragma once
#include <array>
#include <cstddef>
#include <vector>

namespace kp::boxstep {
struct Batch {
    std::array<int, 8> contact{};
    int count = 0, packet = -1, scalar = -1;
    int color = -1; // -1 у пачки с разными цветами
};

struct ColorStage {
    std::size_t end, grain; // конец диапазона, ноль в grain означает последовательный обход
};

// Группа островов, которую решает целиком один поток: тела islandBodies[прошлый bodyEnd, bodyEnd) и пачки
// batches[прошлый batchEnd, batchEnd); у первого острова пачки начинаются с sharedBatches.
struct IslandJob {
    std::size_t bodyEnd, batchEnd;
};

// Номера площадок живут до изменения графа. Указатели на временную память шага сюда не попадают.
// Пачки [0, sharedBatches) решаются стадиями цветов всеми потоками, остальные — по островам.
struct ContactSchedule {
    std::vector<int> scalarOrder;
    std::vector<Batch> batches;
    std::vector<ColorStage> scalarStages, packetStages;
    std::vector<IslandJob> islands;
    std::vector<int> islandBodies;
    std::size_t packets = 0, scalars = 0, sharedBatches = 0;
    bool initialized = false, reused = false, islandMode = false;
};
} // namespace kp::boxstep
