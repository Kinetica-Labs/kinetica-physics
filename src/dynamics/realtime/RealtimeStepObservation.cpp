// Основной шаг глазами приборов: касания последнего кадра как пары тел.

#include "RealtimeStep.hpp"

#include <algorithm>

namespace kp {

int RealtimeStep::solvedPoints() const {
    int points = 0;
    for (const ContactEdge& edge : m_now.edges) points += edge.pointCount;
    return points;
}

void RealtimeStep::observe(std::vector<ContactPair>& pairs) const {
    pairs.clear();
    pairs.reserve(m_now.edges.size());
    for (const Contact& contact : m_now.contacts) {
        ContactPair& pair = pairs.emplace_back();
        pair.a = contact.key[0];
        pair.b = contact.key[1];
        pair.partA = contact.key[2];
        pair.partB = contact.key[3];
        pair.reach = kSpeculativeDistance;
        pair.distance = pair.reach;
        pair.manifold.normal = toReal(contact.normal);

        // Точка касания хранится плечом от центра масс тела a; на поверхностях тел она лежит по полузазору в
        // обе стороны от середины между ними.
        const Vector3 origin = m_contactSearch.startPosition(contact.a());
        for (size_t k = 0; k < contact.pointCount; ++k) {
            const Real gap = contact.points[k].separation;
            const Vector3 middle = origin + toReal(contact.points[k].armA);
            const Vector3 halfGap = gap / 2 * pair.manifold.normal;
            pair.manifold.add({middle - halfGap, middle + halfGap, gap, contact.featureIds[k]});
            pair.distance = std::min(pair.distance, std::max(gap, Real(0)));
        }
    }
}

} // namespace kp
