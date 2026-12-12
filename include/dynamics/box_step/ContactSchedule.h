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

// Номера площадок живут до изменения графа. Указатели на временную память шага сюда не попадают.
struct ContactSchedule {
    std::vector<int> scalarOrder;
    std::vector<Batch> batches;
    std::vector<ColorStage> scalarStages, packetStages;
    std::size_t packets = 0, scalars = 0;
    bool initialized = false, reused = false;
};
} // namespace kp::boxstep
