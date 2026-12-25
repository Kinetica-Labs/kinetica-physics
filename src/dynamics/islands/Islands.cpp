#include "Islands.h"

#include <algorithm>
#include <numeric>

namespace kp {

Islands::Islands(const std::vector<Body>& bodies, const EdgeArray& edges, const JointSet& joints)
    : m_root(bodies.size()), m_hasContacts(bodies.size(), 0) {
    std::iota(m_root.begin(), m_root.end(), 0);

    // Корень множества — его меньшее тело. Путь к корню сокращается через одного (половинное сжатие).
    const auto findRoot = [&](int body) {
        while (m_root[body] != body) {
            m_root[body] = m_root[m_root[body]];
            body = m_root[body];
        }
        return body;
    };
    const auto unite = [&](int one, int other) {
        const int a = findRoot(one);
        const int b = findRoot(other);
        m_root[std::max(a, b)] = std::min(a, b);
    };

    for (const ContactEdge& edge : edges) {
        m_hasContacts[edge.a] = m_hasContacts[edge.b] = 1;
        if (edge.isActiveA && edge.isActiveB) unite(edge.a, edge.b);
    }
    for (const Joint& joint : joints)
        if (joint.holds() && !bodies[joint.a].isStatic() && !bodies[joint.b].isStatic()) unite(joint.a, joint.b);

    // Корень меньше своих тел, поэтому при обходе по порядку его место уже окончательное.
    for (int& root : m_root) root = m_root[root];
}

} // namespace kp
