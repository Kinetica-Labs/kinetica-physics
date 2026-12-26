#pragma once
// Тела, разложенные на группы объединением множеств (Tarjan 1975). Имя группы — её меньшее тело, поэтому ответ не
// зависит от порядка объединений.

#include "memory/StepMemory.hpp"

#include <algorithm>
#include <numeric>

namespace kp {

class DisjointSets {
public:
    explicit DisjointSets(size_t count) : m_root(count) { std::iota(m_root.begin(), m_root.end(), 0); }

    int find(int item) {
        while (m_root[item] != item) item = m_root[item] = m_root[m_root[item]]; // путь сжимается вдвое
        return item;
    }
    void unite(int one, int other) {
        const int a = find(one);
        const int b = find(other);
        m_root[std::max(a, b)] = std::min(a, b);
    }

private:
    StepArray<int> m_root;
};

} // namespace kp
