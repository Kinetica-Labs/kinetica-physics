#include <dynamics/time_stepping/PairReach.h>

#include <collision/PairFinder.h>

#include <algorithm>

namespace kp {

// c простого тела — maxPointSpeed при единичном моменте импульса и нулевой скорости; у части
// составного тела граница та же, что в examinePair: наибольший I⁻¹ на охватывающий радиус части.
PairReach::PairReach(const std::vector<Body>& bodies, const std::vector<ContactPair>& pairs, Vector3 gravity, Real time, Real slack)
    : m_gravity(gravity), m_slack(slack), m_least(bodies.size(), 0), m_most(bodies.size(), 0), m_next(bodies.size()) {
    for (size_t i = 0; i < bodies.size(); ++i) {
        const Body& body = bodies[i];
        if (body.isStatic() || (!body.shape && !body.parts)) continue;
        if (!body.parts) {
            Body probe = body;
            probe.linearMomentum = {}, probe.angularMomentum = {1, 0, 0};
            m_least[i] = m_most[i] = maxPointSpeed(probe);
            continue;
        }
        const Vector3 inverse = body.mass.inverseInertia;
        const Real spin = std::max({inverse.x, inverse.y, inverse.z});
        for (size_t k = 0; k < body.parts->size(); ++k) {
            const Real c = spin * ((*body.parts)[k].placement.position.length() + (*body.parts)[k].shape->boundingRadius());
            m_least[i] = k ? std::min(m_least[i], c) : c, m_most[i] = std::max(m_most[i], c);
        }
    }
    m_listed.reserve(pairs.size());
    for (const ContactPair& pair : pairs) m_listed.push_back({pair.a, pair.b, pair.partA, pair.partB});
    std::sort(m_listed.begin(), m_listed.end());
    allow(bodies, time);
}

// Наибольший путь точки тела за время time: (|v| + g t + F t / m) t по линейной части и (|L| + |τ| t) t по угловой.
PairReach::Path PairReach::budget(const Body& body, Real time) const {
    if (body.isStatic()) return {};
    return {(body.linearVelocity().length() + m_gravity.length() * time + body.mass.inverseMass * body.force.length() * time) * time,
            (body.angularMomentum.length() + body.torque.length() * time) * time};
}

void PairReach::allow(const std::vector<Body>& bodies, Real time) {
    m_allowed.assign(bodies.size(), {}), m_spent.assign(bodies.size(), {});
    for (size_t i = 0; i < bodies.size(); ++i) m_allowed[i] = budget(bodies[i], time);
}

// Тела, чьи пары доищутся: вышедшие за границу и те, чей путь за remaining при нынешних скоростях длиннее остатка прежней границы —
// только у такого тела досягаемость больше проверенной списком. Путь линеен по c, поэтому хватает концов отрезка c.
void PairReach::mark(const std::vector<Body>& bodies, Real remaining) {
    for (size_t i = 0; i < bodies.size(); ++i) {
        const Path fresh = budget(bodies[i], remaining);
        const Real linear = fresh.linear - (m_allowed[i].linear - m_spent[i].linear), angular = fresh.angular - (m_allowed[i].angular - m_spent[i].angular);
        m_over[i] = m_over[i] || std::max(linear + m_least[i] * angular, linear + m_most[i] * angular) > 0;
    }
}

// Путь линеен по c, поэтому выход за границу у какой-нибудь части тела виден на концах отрезка c.
bool PairReach::exceeded(const std::vector<Body>& bodies, Real h) {
    bool any = false;
    m_over.assign(bodies.size(), 0);
    for (size_t i = 0; i < bodies.size(); ++i) {
        if (bodies[i].isStatic()) continue;
        m_next[i] = {bodies[i].linearVelocity().length() * h, bodies[i].angularMomentum.length() * h};
        const Real linear = m_spent[i].linear + m_next[i].linear - m_allowed[i].linear, angular = m_spent[i].angular + m_next[i].angular - m_allowed[i].angular;
        m_over[i] = std::max(linear + m_least[i] * angular, linear + m_most[i] * angular) > m_slack;
        any = any || m_over[i];
    }
    return any;
}

void PairReach::spend() {
    for (size_t i = 0; i < m_spent.size(); ++i) m_spent[i].linear += m_next[i].linear, m_spent[i].angular += m_next[i].angular;
}

StepArray<ContactPair> PairReach::discover(const std::vector<Body>& bodies, const JointSet& joints, Real remaining, Real boundary) {
    mark(bodies, remaining);
    PairFinder finder(bodies, m_gravity);
    finder.boundary = boundary, finder.known = &m_listed; // пары списка заново не проверяются: нужны только новые
    finder.involving = &m_over;                           // и только у тел с досягаемостью длиннее проверенной
    StepArray<ContactPair> fresh;
    for (const ContactPair& pair : finder.pairs(remaining, joints)) fresh.push_back(pair);
    for (const ContactPair& pair : fresh) m_listed.push_back({pair.a, pair.b, pair.partA, pair.partB});
    std::sort(m_listed.begin(), m_listed.end());
    allow(bodies, remaining);
    return fresh;
}

} // namespace kp
