#pragma once
#include <math/StepMemory.h>
#include <algorithm>
#include <array>

namespace kp::boxstep {
struct Batch {
    std::array<int, 8> contact{};
    int count = 0, packet = -1;
};

// after[b] — первый пакет после последнего импульса тела b. Любая позиция начиная с него
// сохраняет порядок чтения и записи скоростей. Неподвижная опора доступна только для чтения.
class PacketOrder {
public:
    explicit PacketOrder(size_t bodyCount) : after_(bodyCount, 0) {}

    void insert(int id, int a, int b) {
        int first = 0;
        if (a >= 0) first = after_[a];
        if (b >= 0) first = std::max(first, after_[b]);
        const int index = vacancy(first);
        if (index == int(batches.size())) {
            batches.emplace_back();
            next_.push_back(index);
        }
        Batch& batch = batches[index];
        batch.contact[batch.count++] = id;
        if (batch.count == 8) next_[index] = vacancy(index + 1);
        if (a >= 0) after_[a] = index + 1;
        if (b >= 0) after_[b] = index + 1;
    }

    StepArray<Batch> batches;
private:
    StepArray<int> after_, next_;

    int vacancy(int start) {
        int end = start;
        while (end < int(next_.size()) && next_[end] != end) end = next_[end];
        while (start != end) {
            const int following = next_[start];
            next_[start] = end;
            start = following;
        }
        return end;
    }
};

} // namespace kp::boxstep
