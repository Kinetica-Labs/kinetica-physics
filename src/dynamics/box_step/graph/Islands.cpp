#include "Islands.h"

namespace kp::boxstep {
namespace {

// Решатель пишет в тело импульс, только если у него есть масса.
bool takesImpulse(const BodySolverData& body) { return body.invMass > 0; }

// Ведомое тело движется по заданной скорости, но импульсов не принимает.
bool movesWithoutImpulse(const BodySolverData& body) { return body.moving && !takesImpulse(body); }

} // namespace

StepArray<ContactEdge> contactEdges(const PairList& list, const StepArray<BodySolverData>& bodies)
{
    StepArray<ContactEdge> edges(list.contacts.size());
    for (size_t i = 0; i < edges.size(); ++i) {
        const ContactConstraint& contact = list.contacts[i];
        const BodySolverData& a = bodies[size_t(contact.a)];
        const BodySolverData& b = bodies[size_t(contact.b)];
        const int written = takesImpulse(a) ? contact.a : contact.b;
        const int other = takesImpulse(a) && takesImpulse(b) ? contact.b : kShared;
        edges[i] = {written, other, movesWithoutImpulse(a) || movesWithoutImpulse(b)};
    }
    return edges;
}

BodyIslands::BodyIslands(const StepArray<ContactEdge>& edges, const StepArray<BodySolverData>& bodies)
    : m_parent(bodies.size()), m_number(bodies.size(), kShared)
{
    std::iota(m_parent.begin(), m_parent.end(), 0);
    for (const ContactEdge& edge : edges)
        if (edge.other != kShared) m_parent[size_t(root(edge.written))] = root(edge.other);

    const StepArray<size_t> contacts = contactsPerRoot(edges);
    StepArray<int> islandOfRoot(bodies.size(), kShared);
    for (size_t body = 0; body < bodies.size(); ++body) {
        const int top = root(int(body));
        const bool solvedAlone = bodies[body].moving && takesImpulse(bodies[body]) && contacts[size_t(top)] <= kMaxContacts;
        if (!solvedAlone) continue;
        int& island = islandOfRoot[size_t(top)];
        if (island == kShared) island = int(m_count++);
        m_number[body] = island;
    }
}

// Корень с сокращением пути через одного (половинное сжатие).
int BodyIslands::root(int body)
{
    while (m_parent[size_t(body)] != body) body = m_parent[size_t(body)] = m_parent[size_t(m_parent[size_t(body)])];
    return body;
}

// Касаний у каждого корня; касание с ведомым телом делает остров общим (больше kMaxContacts).
StepArray<size_t> BodyIslands::contactsPerRoot(const StepArray<ContactEdge>& edges)
{
    StepArray<size_t> count(m_parent.size(), 0);
    for (const ContactEdge& edge : edges) {
        size_t& contacts = count[size_t(root(edge.written))];
        contacts = edge.driven ? kMaxContacts + 1 : contacts + 1;
    }
    return count;
}

IslandGroups::IslandGroups(const PairList& list, const StepArray<BodySolverData>& bodies)
    : m_edges(contactEdges(list, bodies)), m_islands(m_edges, bodies), m_group(m_islands.count()), m_contactGroup(m_edges.size())
{
    // Вес острова — его касания и тела; острова по порядку набираются в группу, пока она не наберёт kMinItems.
    StepArray<size_t> items(m_islands.count(), 0);
    for (const ContactEdge& edge : m_edges)
        if (m_islands.of(edge.written) != kShared) ++items[size_t(m_islands.of(edge.written))];
    for (size_t body = 0; body < bodies.size(); ++body)
        if (m_islands.of(int(body)) != kShared) ++items[size_t(m_islands.of(int(body)))];

    size_t filled = 0;
    for (size_t island = 0; island < items.size(); ++island) {
        if (filled >= kMinItems) ++m_count, filled = 0;
        m_group[island] = int(m_count);
        filled += items[island];
    }
    if (!items.empty()) ++m_count;
    for (size_t i = 0; i < m_edges.size(); ++i) m_contactGroup[i] = ofBody(m_edges[i].written);
}

int IslandGroups::ofBody(int body) const
{
    const int island = m_islands.of(body);
    return island == kShared ? kShared : m_group[size_t(island)];
}

} // namespace kp::boxstep
