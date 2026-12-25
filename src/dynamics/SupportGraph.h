#pragma once
// Слои опор от неподвижного основания. Порядок меняет обход, а не массу тел.
#include <body/Body.h>
#include <math/StepMemory.h>
#include <algorithm>
#include <utility>

namespace kp {

class SupportGraph {
public:
    SupportGraph(const std::vector<Body>& bodies, Vector3 down)
        : m_bodies(bodies), m_down(down), m_head(bodies.size(), -1), m_layer(bodies.size(), -1) {
        for (size_t i = 0; i < bodies.size(); ++i) {
            if (bodies[i].isStatic() && !isDriven(bodies[i])) {
                m_layer[i] = 0;
                m_queue.push_back(int(i));
            }
        }
    }

    bool hasBase() const { return !m_queue.empty(); }

    void add(size_t contact, int a, int b, Vector3 normal) {
        const Real alignment = normal.dot(m_down);
        if (alignment == 0 || isDriven(m_bodies[a]) || isDriven(m_bodies[b])) return;
        const int lower = alignment < 0 ? a : b;
        const int upper = alignment < 0 ? b : a;
        if (m_bodies[upper].isStatic()) return;
        m_edges.push_back({contact, lower, upper, m_head[lower]});
        m_head[lower] = int(m_edges.size()) - 1;
    }

    StepArray<std::pair<int, size_t>> ordered() {
        for (size_t i = 0; i < m_queue.size(); ++i) {
            const int lower = m_queue[i];
            for (int e = m_head[lower]; e >= 0; e = m_edges[e].next) {
                const int upper = m_edges[e].upper;
                if (m_layer[upper] >= 0) continue;
                m_layer[upper] = m_layer[lower] + 1;
                m_queue.push_back(upper);
            }
        }
        StepArray<std::pair<int, size_t>> ranked;
        for (const Edge& edge : m_edges)
            if (m_layer[edge.lower] >= 0) ranked.emplace_back(m_layer[edge.lower], edge.contact);
        std::sort(ranked.begin(), ranked.end()); // при равенстве слоя — в исходном порядке пар
        return ranked;
    }

private:
    struct Edge {
        size_t contact;
        int lower, upper, next;
    };
    const std::vector<Body>& m_bodies;
    Vector3 m_down;
    StepArray<int> m_head, m_layer, m_queue;
    StepArray<Edge> m_edges;
};

template<class Collect, class Visit>
void sweepSupports(const std::vector<Body>& bodies, Vector3 down, Collect collect, Visit visit) {
    if (down.lengthSquare() == 0) return;
    const StepMemory::Scope scratch;
    SupportGraph graph(bodies, down);
    if (!graph.hasBase()) return;
    collect(graph);
    const auto order = graph.ordered();
    for (const auto& entry : order) visit(entry.second, false);
    for (auto it = order.rbegin(); it != order.rend(); ++it) visit(it->second, true);
}

} // namespace kp
