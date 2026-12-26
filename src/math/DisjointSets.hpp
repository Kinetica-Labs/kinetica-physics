#pragma once
// Непересекающиеся множества (Tarjan 1975): члены 0 … count − 1 объединяются парами, пока не останется по
// множеству на каждую связанную группу. Корень множества — его меньший член, поэтому ответ не зависит от порядка
// объединений.

#include "memory/StepMemory.hpp"

#include <algorithm>
#include <numeric>

namespace kp {

class DisjointSets {
public:
    // Сначала каждый член — сам себе множество.
    explicit DisjointSets(size_t count) : m_parent(count) { std::iota(m_parent.begin(), m_parent.end(), 0); }

    // Путь к корню по дороге сокращается вдвое: следующий поиск короче.
    int rootOf(int member) {
        while (m_parent[size_t(member)] != member) {
            int& parent = m_parent[size_t(member)];
            parent = m_parent[size_t(parent)];
            member = parent;
        }
        return member;
    }

    void unite(int one, int other) {
        const auto [smaller, larger] = std::minmax({rootOf(one), rootOf(other)});
        m_parent[size_t(larger)] = smaller;
    }

    // Корень каждого члена. Родитель меньше своего члена, поэтому при обходе по порядку он уже указывает на корень.
    const StepArray<int>& roots() {
        for (int& parent : m_parent) parent = m_parent[size_t(parent)];
        return m_parent;
    }

private:
    StepArray<int> m_parent;
};

} // namespace kp
