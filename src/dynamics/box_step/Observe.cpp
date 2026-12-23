// Шаг M глазами приборов: касания как пары тел и состояния тел посреди кадра.

#include "body/BodyState.h"
#include <dynamics/box_step/BoxStep.h>

#include <algorithm>

namespace kp {

int BoxStep::solvedPoints() const
{
    int points = 0;
    for (const boxstep::ContactEdge& edge : m_now.edges) points += edge.points;
    return points;
}

void BoxStep::observe(std::vector<ContactPair>& pairs) const
{
    pairs.clear();
    pairs.reserve(m_now.edges.size());
    for (const boxstep::Contact& contact : m_now.contacts) {
        ContactPair& pair = pairs.emplace_back();
        pair.a = contact.key[0], pair.b = contact.key[1], pair.partA = contact.key[2], pair.partB = contact.key[3];
        pair.reach = boxstep::kSpeculation, pair.distance = pair.reach;
        pair.manifold.normal = real(contact.normal);
        const Vector3 origin = m_geometry.origin(contact.a());
        for (size_t k = 0; k < contact.count; ++k) {
            const Real gap = contact.points[k].separation;
            const Vector3 middle = origin + real(contact.points[k].a), half = gap / 2 * pair.manifold.normal;
            pair.manifold.add({middle - half, middle + half, gap, contact.features[k]});
            pair.distance = std::min(pair.distance, std::max(gap, Real(0)));
        }
    }
}

bool BoxStep::live(size_t body, LiveBody& out) const
{
    if (!m_live || body >= m_liveCount) return false;
    const boxstep::BodyState& state = m_live[body];
    const auto turn = state.deltaRotation;
    out = {real(state.v), real(state.w), real(state.deltaPosition), Quaternion{Real(turn.w), Real(turn.v.x), Real(turn.v.y), Real(turn.v.z)}};
    return true;
}

} // namespace kp
