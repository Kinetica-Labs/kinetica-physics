#pragma once
// Кто и в каком порядке решает касания кадра. Тела поделены на области — соседние места кучи (ShapeTree::region), — и у тела один
// хозяин: касания внутри области решает один поток подряд, никого не ожидая. Касания между областями — внутри области следующего уровня,
// соседние kSpan областей которого слиты в одну, и так до единственной. Уровней — логарифм числа тел, ждут друг друга только между ними.
// Номера касаний живут, пока граф прежний.

#include <array>
#include <cstddef>
#include <vector>

namespace kp::boxstep {

struct Batch { // до восьми касаний без общих подвижных тел
    std::array<int, 8> contact{};
    int count = 0, packet = -1, scalar = -1; // место пачки у широкого решателя или первого касания у поштучного
};

struct ContactSchedule { // касания с признаком passed: прочие решаются точно (ConeIslands, Pillars) или стоят (RestingIslands)
    std::vector<Batch> batches;          // уровни подряд, в уровне — области подряд
    std::vector<std::size_t> regions;    // конец пачек каждой области
    std::vector<std::size_t> levels;     // конец областей каждого уровня в regions
    std::size_t packets = 0, scalars = 0, wideContacts = 0;
    bool initialized = false, reused = false;

    std::size_t firstBatch(std::size_t region) const { return region ? regions[region - 1] : 0; }
};

} // namespace kp::boxstep
