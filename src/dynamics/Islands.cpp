#include "Islands.hpp"

#include "math/DisjointSets.hpp"

namespace kp {

Islands::Islands(const std::vector<Body>& bodies, const EdgeArray& edges, const JointSet& joints)
    : m_hasContacts(bodies.size(), 0) {
    DisjointSets sets(bodies.size());
    for (const ContactEdge& edge : edges) {
        m_hasContacts[edge.a] = m_hasContacts[edge.b] = 1;
        if (edge.isActiveA && edge.isActiveB) sets.unite(edge.a, edge.b);
    }
    for (const Joint& joint : joints)
        if (joint.holds() && !bodies[joint.a].hasInfiniteMass() && !bodies[joint.b].hasInfiniteMass())
            sets.unite(joint.a, joint.b);
    m_root = sets.roots();
}

} // namespace kp
