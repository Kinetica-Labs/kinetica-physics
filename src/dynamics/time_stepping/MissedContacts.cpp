#include <math/StepMemory.h>
#include <dynamics/time_stepping/MissedContacts.h>
#include <collision/SeparationMemory.h>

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

MissedContacts::MissedContacts(const std::vector<ContactPair>& pairs, const std::vector<Body>& bodies, StepArray<size_t> owner, Real depth, Real boundary, Real band)
    : listed_(pairs), owner_(std::move(owner)), depth_(depth), boundary_(boundary), band_(band) {
    radiusA_.reserve(pairs.size()), radiusB_.reserve(pairs.size()), bodyA_.reserve(pairs.size()), bodyB_.reserve(pairs.size());
    for (const ContactPair& pair : pairs) measure(pair, bodies);
}

void MissedContacts::measure(const ContactPair& pair, const std::vector<Body>& bodies) {
    radiusA_.push_back(radiusOf(bodies[size_t(pair.a)], pair.partA)), radiusB_.push_back(radiusOf(bodies[size_t(pair.b)], pair.partB));
    bodyA_.push_back(pair.a), bodyB_.push_back(pair.b);
    if (band_ > 0 && pair.manifold.count == 0 && pair.manifold.normal.lengthSquare() > 0) {
        pending_.push_back({bodyA_.size() - 1, pair.manifold.normal, {}, {}, {}, 0});
        rememberPlane(pending_.back(), bodies);
    }
}

void MissedContacts::adopt(const ContactPair& pair, const std::vector<Body>& bodies, bool withContact) {
    if (withContact) owner_.push_back(pairCount());
    adopted_.push_back(pair), measure(pair, bodies);
}

void MissedContacts::rememberPlane(Plane& plane, const std::vector<Body>& bodies) const {
    const auto& key = pair(plane.index);
    const Body &a = bodies[size_t(key.a)], &b = bodies[size_t(key.b)];
    plane.apart = b.position - a.position, plane.turnA = a.orientation, plane.turnB = b.orientation;
    plane.gap = gapAlongParts(viewOf(a, key.partA), viewOf(b, key.partB), plane.normal);
}

// Опорные плоскости: g(t) ≥ g₀ + n·Δ(xB−xA) − χA RA − χB RB. За h вращение
// съедает ещё не больше h (|ωA|max RA + |ωB|max RB), м. Импульсы уже приложены.
bool MissedContacts::activate(StepArray<SoftContact>& contacts, const std::vector<Body>& bodies, const StepArray<SolverBody>& states, Real h, const Maker& make) {
    if (pending_.empty()) return false;
    StepArray<Real> spin(bodies.size());
    for (size_t i = 0; i < bodies.size(); ++i) {
        const auto& b = bodies[i];
        const auto inv = b.mass.inverseInertia;
        spin[i] = b.isStatic() ? states[i].w.length() : b.angularMomentum.length() * std::max({inv.x, inv.y, inv.z});
    }
    const size_t before = contacts.size();
    const auto activated = [&](Plane& plane) {
        const size_t p = plane.index;
        const auto& key = pair(p);
        const size_t ia = size_t(key.a), ib = size_t(key.b);
        const Body &a = bodies[ia], &b = bodies[ib];
        const Vector3 velocity = states[ib].v - states[ia].v;
        const Real rotation = h * (spin[ia] * radiusA_[p] + spin[ib] * radiusB_[p]);
        const Real closing = std::max(Real(0), -h * plane.normal.dot(velocity)) + rotation;
        const Real shift = plane.normal.dot((b.position - a.position) - plane.apart);
        const Real turn = rotationChord(a.orientation, plane.turnA) * radiusA_[p] + rotationChord(b.orientation, plane.turnB) * radiusB_[p];
        if (plane.gap + shift - turn > std::max(band_, closing) + kContactDistance) return false;
        rememberPlane(plane, bodies);
        if (plane.gap > std::max(band_, closing) + kContactDistance) return false;
        const Real reach = std::max(band_, h * velocity.length() + rotation);
        auto now = examinePairWithin(a.part(key.partA), b.part(key.partB), reach, boundary_);
        if (!now || !now->manifold.count) return false;
        now->a = key.a, now->b = key.b, now->partA = key.partA, now->partB = key.partB;
        contacts.push_back(make(*now)), owner_.push_back(p);
        return true;
    };
    size_t kept = 0;
    for (size_t i = 0; i < pending_.size(); ++i) {
        if (activated(pending_[i])) continue;
        if (kept != i) pending_[kept] = pending_[i];
        ++kept;
    }
    pending_.resize(kept);
    return contacts.size() != before;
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
bool MissedContacts::find(StepArray<SoftContact>& contacts, const std::vector<Body>& bodies, const StepArray<SolverBody>& states, Real h, const Maker& make) {
    StepArray<Real> speed(states.size()), spin(states.size()), shift(states.size()), chord(states.size());
    for (size_t i = 0; i < states.size(); ++i) {
        const Quaternion& q = states[i].turned;
        speed[i] = states[i].v.length(), spin[i] = states[i].w.length(), shift[i] = states[i].moved.length(), chord[i] = 2 * Vector3{q.x, q.y, q.z}.length();
    }
    bool found = false;
    for (size_t p = 0; p < pairCount(); ++p) {
        const size_t a = size_t(bodyA_[p]), b = size_t(bodyB_[p]);
        if ((speed[a] + spin[a] * radiusA_[p] + speed[b] + spin[b] * radiusB_[p]) * h <= depth_) continue;
        const ContactPair& pair = this->pair(p);
        if (pair.distance - (shift[a] + chord[a] * radiusA_[p] + shift[b] + chord[b] * radiusB_[p]) >= -depth_) continue;
        if ((pair.manifold.count > 0 || (band_ > 0 && pair.manifold.normal.lengthSquare() > 0)) &&
            gapAlongParts(viewOf(bodies[a], pair.partA), viewOf(bodies[b], pair.partB), pair.manifold.normal) >= -(known_[p] + depth_)) continue;
        const Body partA = bodies[a].part(pair.partA), partB = bodies[b].part(pair.partB);
        std::optional<ContactPair> now = examinePair(partA, partB, Vector3{}, 0, boundary_);
        if (!now) continue;
        Real deepest = 0;
        for (int k = 0; k < now->manifold.count; ++k) deepest = std::max(deepest, -now->manifold.points[size_t(k)].separation);
        if (deepest <= known_[p] + depth_) continue;
        now->a = pair.a, now->b = pair.b, now->partA = pair.partA, now->partB = pair.partB;
        contacts.push_back(make(*now)), owner_.push_back(p), found = true;
        if (band_ > 0 && pair.manifold.count == 0)
            pending_.erase(std::remove_if(pending_.begin(), pending_.end(), [p](const Plane& plane) { return plane.index == p; }), pending_.end());
    }
    return found;
}

} // namespace kp
