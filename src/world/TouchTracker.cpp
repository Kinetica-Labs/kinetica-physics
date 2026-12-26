#include "TouchTracker.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>

namespace kp {

constexpr Real kPartedGap = Real(0.005); // м: зазор, с которого пара считается разошедшейся
// Доля скорости сближения, которая остаётся после удара. У тел, разминувшихся без касания, она прежняя.
constexpr Real kStoppedShare = Real(0.5);

static bool isBefore(const Touch& x, const Touch& y) {
    if (int(x.a) != int(y.a)) return int(x.a) < int(y.a);
    if (int(x.b) != int(y.b)) return int(x.b) < int(y.b);
    if (x.a != y.a) return x.a.generation() < y.a.generation();
    return x.b.generation() < y.b.generation();
}
static bool isSamePair(const Touch& x, const Touch& y) { return x.a == y.a && x.b == y.b; }

void TouchTracker::startStep(const World& world) {
    const std::vector<Body>& bodies = world.bodies();
    m_now.clear();
    m_cursor = 0;
    m_start.resize(bodies.size());
    for (size_t i = 0; i < bodies.size(); ++i)
        m_start[i] = {world.idAt(int(i)), bodies[i].position, bodies[i].linearVelocity(), bodies[i].angularVelocity(),
                      !bodies[i].hasInfiniteMass()};
}

void TouchTracker::addStrikes(const std::vector<ContactPair>& pairs, const ContactForces& struck,
                              const std::vector<Body>& before) {
    for (const ContactPair& pair : pairs)
        for (const ContactPoint& point : pair.manifold.points) {
            const auto found = struck.find(idOf(pair, point));
            if (found == struck.end() || !(found->second.normal > 0)) continue;
            const Vector3 closing = pointVelocity(before[size_t(pair.a)], point.onA) -
                                    pointVelocity(before[size_t(pair.b)], point.onB);
            m_now.push_back({m_start[size_t(pair.a)].id, m_start[size_t(pair.b)].id,
                             Real(0.5) * (point.onA + point.onB), pair.manifold.normal,
                             std::max(closing.dot(pair.manifold.normal), Real(0))});
        }
}

void TouchTracker::addPoint(const TouchingPoint& point, const World& world, Real dt) {
    const Motion& a = m_start[size_t(point.a)];
    const Motion& b = m_start[size_t(point.b)];
    Touch touch{a.id, b.id, point.position, point.normal, 0};

    // Касание продолжается: скорость удара у него уже спрашивали.
    if (wasTouching(touch) && (point.isPressed || point.gap < kPartedGap)) {
        if (m_now.empty() || !isSamePair(m_now.back(), touch)) m_now.push_back(touch);
        return;
    }

    const auto closingAtEnd = [&] {
        const Body& endA = world.body(a.id);
        const Body& endB = world.body(b.id);
        const Vector3 ofA = endA.linearVelocity() + endA.angularVelocity().cross(point.position - a.position);
        const Vector3 ofB = endB.linearVelocity() + endB.angularVelocity().cross(point.position - b.position);
        return (ofA - ofB).dot(point.normal);
    };
    const Real gap = std::max(point.gap, Real(0));
    const Real closing = std::max((a.velocityAt(point.position) - b.velocityAt(point.position)).dot(point.normal),
                                  Real(0));
    const bool meets = closing > 0 && closing * dt >= gap;
    if (!point.isPressed && !(meets && closingAtEnd() < kStoppedShare * closing)) return;

    // Пока тела проходят оставшийся зазор, их ещё разгоняет тяжесть: v² = v₀² + 2 g s.
    const Real pull = (Real(a.falls) - Real(b.falls)) * world.gravity.dot(point.normal);
    touch.speed = std::sqrt(std::max(closing * closing + 2 * pull * gap, Real(0)));
    m_now.push_back(touch);
}

bool TouchTracker::wasTouching(const Touch& pair) {
    if (m_cursor < m_last.size() && isBefore(pair, m_last[m_cursor])) m_cursor = 0;
    while (m_cursor < m_last.size() && isBefore(m_last[m_cursor], pair)) ++m_cursor;
    return m_cursor < m_last.size() && isSamePair(m_last[m_cursor], pair);
}

// Из всех точек пары остаётся та, где удар быстрее.
void TouchTracker::mergeByPair() {
    const auto isEarlier = [](const Touch& x, const Touch& y) {
        return isSamePair(x, y) ? x.speed > y.speed : isBefore(x, y);
    };
    if (!std::is_sorted(m_now.begin(), m_now.end(), isEarlier)) std::stable_sort(m_now.begin(), m_now.end(), isEarlier);
    m_now.erase(std::unique(m_now.begin(), m_now.end(), isSamePair), m_now.end());
}

TouchTracker::Changes TouchTracker::finishStep(const World& world) {
    // Спящих шаг не считает: их касания прежние.
    const auto rests = [&](BodyId id) {
        return world.contains(id) && (world.body(id).hasInfiniteMass() || world.asleep(id));
    };
    for (const Touch& touch : m_last)
        if (rests(touch.a) && rests(touch.b)) m_now.push_back(touch);
    mergeByPair();

    Changes changes;
    std::set_difference(m_now.begin(), m_now.end(), m_last.begin(), m_last.end(), std::back_inserter(changes.began),
                        isBefore);
    std::set_difference(m_last.begin(), m_last.end(), m_now.begin(), m_now.end(), std::back_inserter(changes.ended),
                        isBefore);
    std::swap(m_now, m_last);
    return changes;
}

} // namespace kp
