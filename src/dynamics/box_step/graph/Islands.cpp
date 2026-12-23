#include "Islands.h"

#include <algorithm>
#include <numeric>

namespace kp::boxstep {

Islands::Islands(const std::vector<Body>& bodies, const EdgeArray& edges, const JointSet& joints) : m_root(bodies.size()), m_touched(bodies.size(), 0)
{
    std::iota(m_root.begin(), m_root.end(), 0);
    // Корень с сокращением пути через одного (половинное сжатие).
    const auto rootOf = [&](int body) {
        while (m_root[size_t(body)] != body) body = m_root[size_t(body)] = m_root[size_t(m_root[size_t(body)])];
        return body;
    };
    const auto join = [&](int one, int other) {
        const int a = rootOf(one), b = rootOf(other);
        m_root[size_t(std::max(a, b))] = std::min(a, b);
    };
    for (const ContactEdge& edge : edges) {
        m_touched[size_t(edge.a)] = m_touched[size_t(edge.b)] = 1;
        if (edge.dynamicA && edge.dynamicB) join(edge.a, edge.b);
    }
    for (const Joint& joint : joints)
        if (joint.holds() && !bodies[size_t(joint.a)].isStatic() && !bodies[size_t(joint.b)].isStatic()) join(joint.a, joint.b);
    for (int& root : m_root) root = m_root[size_t(root)]; // корень меньше своих тел: его место уже окончательно
}

} // namespace kp::boxstep
