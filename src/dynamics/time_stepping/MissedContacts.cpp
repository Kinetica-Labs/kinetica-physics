#include <math/StepMemory.h>
#include <dynamics/time_stepping/MissedContacts.h>

#include <algorithm>

namespace kp {

namespace {

// Часть тела без копии тела: Body::part копирует тело целиком вместе с двумя shared_ptr (атомарные счётчики), а нужны форма и поза.
// Поза — та же формула, что у Body::pose части (placed).
struct PartView {
    const ConvexShape* shape;
    Transform pose;
};
PartView viewOf(const Body& body, int part) {
    if (!body.parts) return {body.shape.get(), body.pose()};
    const Body::Part& piece = (*body.parts)[size_t(part)];
    return {piece.shape.get(), {body.position + body.orientation.rotate(piece.placement.position), body.orientation * piece.placement.orientation}};
}

// Охватывающий радиус части тела от его центра масс.
Real radiusOf(const Body& body, int part) {
    if (!body.parts) return body.boundingRadius();
    const Body::Part& piece = (*body.parts)[size_t(part)];
    return piece.shape ? piece.placement.position.length() + piece.shape->boundingRadius() : Real(0);
}

// gapAlong (collision/ContactPair.cpp) по частям без копий тел: те же действия над теми же числами.
Real gapAlongParts(const PartView& a, const PartView& b, Vector3 n) {
    const Vector3 onA = a.pose.point(a.shape->support(a.pose.localDirection(n)));
    const Vector3 onB = b.pose.point(b.shape->support(b.pose.localDirection(-1 * n)));
    return n.dot(onB - onA) - a.shape->radius - b.shape->radius;
}

} // namespace

MissedContacts::MissedContacts(const std::vector<ContactPair>& pairs, const std::vector<Body>& bodies, StepArray<size_t> owner, Real depth, Real boundary)
    : m_listed(pairs), m_owner(std::move(owner)), m_depth(depth), m_boundary(boundary) {
    m_radiusA.reserve(pairs.size()), m_radiusB.reserve(pairs.size()), m_bodyA.reserve(pairs.size()), m_bodyB.reserve(pairs.size());
    for (const ContactPair& pair : pairs) measure(pair, bodies);
}

void MissedContacts::measure(const ContactPair& pair, const std::vector<Body>& bodies) {
    m_radiusA.push_back(radiusOf(bodies[size_t(pair.a)], pair.partA)), m_radiusB.push_back(radiusOf(bodies[size_t(pair.b)], pair.partB));
    m_bodyA.push_back(pair.a), m_bodyB.push_back(pair.b);
}

void MissedContacts::adopt(const ContactPair& pair, const std::vector<Body>& bodies, bool withContact) {
    if (withContact) m_owner.push_back(pairCount());
    m_adopted.push_back(pair), measure(pair, bodies);
}

// Полная проверка пары дорога, поэтому до неё три дешёвых отсева — каждый доказывает, что глубина
// вырасти на допуск не могла:
//   — точка тела движется не быстрее |v| + |ω| R, и за подшаг точки пары сближаются не больше чем на
//     (|v_a| + |ω_a| R_a + |v_b| + |ω_b| R_b) h;
//   — с начала обновления точка тела ушла не дальше |сдвиг| + 2 |sin(θ/2)| R (хорда поворота), и
//     пара, до которой было дальше, ещё не коснулась;
//   — зазор вдоль любого направления не больше расстояния со знаком
//     (proofs/plane_gap_bounds_distance.smt2): если вдоль прежней нормали пары тела не вошли глубже
//     известного, то и вообще не вошли.
bool MissedContacts::calm(const StepArray<SolverBody>& states, Real h) {
    StepArray<Real> speed(states.size()), spin(states.size()), shift(states.size()), chord(states.size());
    for (size_t i = 0; i < states.size(); ++i) {
        const Quaternion& q = states[i].turned;
        speed[i] = states[i].v.length(), spin[i] = states[i].w.length(), shift[i] = states[i].moved.length(), chord[i] = 2 * Vector3{q.x, q.y, q.z}.length();
    }
    m_suspects.clear();
    for (size_t p = 0; p < pairCount(); ++p) {
        const size_t a = size_t(m_bodyA[p]), b = size_t(m_bodyB[p]);
        if ((speed[a] + spin[a] * m_radiusA[p] + speed[b] + spin[b] * m_radiusB[p]) * h <= m_depth) continue;
        if (pair(p).distance - (shift[a] + chord[a] * m_radiusA[p] + shift[b] + chord[b] * m_radiusB[p]) >= -m_depth) continue;
        m_suspects.push_back(p);
    }
    return m_suspects.empty();
}

// Третий отсев и полная проверка — у пар, отобранных calm.
bool MissedContacts::find(StepArray<SoftContact>& contacts, const std::vector<Body>& bodies, const Maker& make) {
    bool found = false;
    for (const size_t p : m_suspects) {
        const size_t a = size_t(m_bodyA[p]), b = size_t(m_bodyB[p]);
        const ContactPair& pair = this->pair(p);
        if (pair.manifold.count > 0 && gapAlongParts(viewOf(bodies[a], pair.partA), viewOf(bodies[b], pair.partB), pair.manifold.normal) >= -(m_known[p] + m_depth)) continue;
        const Body partA = bodies[a].part(pair.partA), partB = bodies[b].part(pair.partB);
        std::optional<ContactPair> now = examinePair(partA, partB, Vector3{}, 0, m_boundary);
        if (!now) continue;
        Real deepest = 0;
        for (int k = 0; k < now->manifold.count; ++k) deepest = std::max(deepest, -now->manifold.points[size_t(k)].separation);
        if (deepest <= m_known[p] + m_depth) continue;
        now->a = pair.a, now->b = pair.b, now->partA = pair.partA, now->partB = pair.partB;
        contacts.push_back(make(*now)), m_owner.push_back(p), found = true;
    }
    return found;
}

} // namespace kp
