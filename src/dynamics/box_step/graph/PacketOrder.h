#pragma once
#include <math/StepMemory.h>
#include <algorithm>
#include <dynamics/box_step/ContactSchedule.h>

namespace kp::boxstep {
// after[b] — первый пакет после последнего импульса тела b. Любая позиция начиная с него
// сохраняет порядок чтения и записи скоростей. Неподвижная опора доступна только для чтения.
class PacketOrder {
public:
    PacketOrder(size_t bodyCount, std::vector<Batch>& output) : m_batches(output), m_after(bodyCount, 0) {
        m_batches.clear();
    }

    void insert(int id, int a, int b, int color = -1) {
        int first = 0;
        if (a >= 0) first = m_after[a];
        if (b >= 0) first = std::max(first, m_after[b]);
        const int index = vacancy(first);
        if (index == int(m_batches.size())) {
            m_batches.emplace_back();
            m_next.push_back(index);
        }
        Batch& batch = m_batches[index];
        if (!batch.count) batch.color = color;
        else if (batch.color != color) batch.color = -1;
        batch.contact[batch.count++] = id;
        if (batch.count == 8) m_next[index] = vacancy(index + 1);
        if (a >= 0) m_after[a] = index + 1;
        if (b >= 0) m_after[b] = index + 1;
    }

private:
    std::vector<Batch>& m_batches;
    StepArray<int> m_after, m_next;

    int vacancy(int start) {
        int end = start;
        while (end < int(m_next.size()) && m_next[end] != end) end = m_next[end];
        while (start != end) {
            const int following = m_next[start];
            m_next[start] = end;
            start = following;
        }
        return end;
    }
};

} // namespace kp::boxstep
