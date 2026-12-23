#include <dynamics/time_stepping/FrictionIslands.h>
#include <dynamics/time_stepping/CoupledFriction.h>
#include <algorithm>
#include <numeric>

namespace kp {
namespace {
// Нумеруем только подвижные тела, связанные контактами или сочленениями.
// Рабочие векторы потока переиспользуются на следующем подшаге.
class Components {
public:
    void build(const StepArray<SolverBody>& states, const std::vector<std::pair<int,int>>& edges) {
        m_ids.clear();
        for (const auto& [a,b] : edges) for (int id : {a,b})
            if (states[size_t(id)].inverseMass > 0) m_ids.push_back(id);
        std::sort(m_ids.begin(), m_ids.end());
        m_ids.erase(std::unique(m_ids.begin(), m_ids.end()), m_ids.end());
        m_parent.resize(m_ids.size());
        std::iota(m_parent.begin(), m_parent.end(), 0);
        for (const auto& [a,b] : edges) {
            const int i = root(a), j = root(b);
            if (i >= 0 && j >= 0) m_parent[size_t(std::max(i,j))] = std::min(i,j);
        }
    }
    int of(int a, int b) {
        const int i = root(a);
        return i >= 0 ? i : root(b);
    }
    size_t size() const { return m_ids.size(); }
private:
    int root(int id) {
        const auto p = std::lower_bound(m_ids.begin(), m_ids.end(), id);
        if (p == m_ids.end() || *p != id) return -1;
        int i = int(p - m_ids.begin());
        while (m_parent[size_t(i)] != i) i = m_parent[size_t(i)] = m_parent[size_t(m_parent[size_t(i)])];
        return i;
    }
    std::vector<int> m_ids, m_parent;
};

struct Island {
    size_t contacts[2]{}, count = 0;
    std::vector<size_t> guides;
    bool hasSoft = false;
    bool coupled() const { return count == 2 && !hasSoft; }
    void append(size_t c) { if (count < 2) contacts[count] = c; ++count; }
};

class Partition {
public:
    void build(const StepArray<SoftContact>& contacts, const StepArray<SolverBody>& states,
               const DirectJoints& locked, const StepArray<SoftJoint>& soft) {
        m_edges.clear();
        m_present.clear();
        for (size_t i = 0; i < contacts.size(); ++i) {
            if (!CoupledFriction::participates(contacts[i])) continue;
            m_present.push_back(i);
            const auto row = contacts[i].normalRow(0);
            m_edges.emplace_back(row.a, row.b);
        }
        for (const auto& b : locked.rows()) m_edges.emplace_back(b.a,b.b);
        for (const auto& s : soft) m_edges.emplace_back(s.firstRow().a,s.firstRow().b);
        m_groups.build(states, m_edges);
        m_slots.assign(m_groups.size(), -1);
        m_used = 0;
        for (size_t i : m_present) {
            const auto row = contacts[i].normalRow(0);
            const int root = m_groups.of(row.a,row.b);
            if (root >= 0) ensure(size_t(root)).append(i);
        }
        for (const auto& link : soft)
            if (auto* group = find(link.firstRow())) group->hasSoft = true;
        for (size_t i = 0; i < locked.rows().size(); ++i)
            if (auto* group = find(locked.rows()[i]); group && group->coupled()) group->guides.push_back(i);
    }
    auto begin() const { return m_islands.begin(); }
    auto end() const { return m_islands.begin() + m_used; }

private:
    Island& ensure(size_t root) {
        int& slot = m_slots[root];
        if (slot >= 0) return m_islands[size_t(slot)];
        slot = int(m_used++);
        if (m_islands.size() < m_used) m_islands.emplace_back();
        Island& island = m_islands[size_t(slot)];
        island.count = 0;
        island.hasSoft = false;
        island.guides.clear();
        return island;
    }
    Island* find(const Bond& b) {
        const int root = m_groups.of(b.a,b.b);
        if (root < 0 || m_slots[size_t(root)] < 0) return nullptr;
        return &m_islands[size_t(m_slots[size_t(root)])];
    }
    Components m_groups;
    std::vector<std::pair<int,int>> m_edges;
    std::vector<int> m_slots;
    std::vector<size_t> m_present;
    std::vector<Island> m_islands;
    size_t m_used = 0;
};

// Направляющие острова перечислены в порядке мировой матрицы. Если здесь все её строки,
// готовое разложение уже подходит. Иначе собираем только строки этого острова.
const DirectJoints& islandGuides(const Island& island, const DirectJoints& locked,
                                const StepArray<SolverBody>& states, DirectJoints& subset) {
    if (island.guides.size() == locked.rows().size()) return locked;
    subset.clear();
    for (size_t k : island.guides) subset.add(locked.rows()[k], locked.accumulated(k));
    subset.assemble(states);
    return subset;
}
}

void solveFrictionIslands(StepArray<SoftContact>& contacts, StepArray<SolverBody>& states, const DirectJoints& locked,
                          const StepArray<SoftJoint>& soft, ContactLevels& levels, Real h, Real rollingArm) {
    StepArray<char> solved;
    if (contacts.size() >= 2) {
        thread_local Partition islands;
        islands.build(contacts, states, locked, soft);
        DirectJoints subset;
        for (const Island& island : islands) {
            if (!island.coupled()) continue;
            CoupledFriction pair(contacts[island.contacts[0]], contacts[island.contacts[1]]);
            if (!pair.solve(states, islandGuides(island, locked, states, subset), h, rollingArm)) continue;
            if (solved.empty()) solved.assign(contacts.size(), 0);
            solved[island.contacts[0]] = solved[island.contacts[1]] = 1;
        }
    }
    levels.each(contacts, states, [&](size_t c) {
        if (solved.empty() || !solved[c]) contacts[c].solveFriction(states, h, rollingArm);
    });
}
}
