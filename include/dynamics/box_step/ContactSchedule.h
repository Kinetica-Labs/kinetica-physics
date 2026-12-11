#pragma once
#include <array>
#include <vector>

namespace kp::boxstep {
struct Batch {
    std::array<int, 8> contact{};
    int count = 0, packet = -1;
};

// Номера площадок живут до изменения графа. Указатели на временную память шага сюда не попадают.
struct ContactSchedule {
    std::vector<int> scalarOrder;
    std::vector<Batch> batches;
    bool initialized = false, reused = false;
};
} // namespace kp::boxstep
