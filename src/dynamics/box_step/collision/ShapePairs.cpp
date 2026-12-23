// Части тел в начале кадра. Соседей даёт дерево (Neighbours.cpp), касания соседей ищет ContactSearch.cpp.

#include "../body/BodyState.h"
#include "../threads/ColorPass.h"
#include "BodyPath.h"
#include <dynamics/box_step/ShapePairs.h>

#include <algorithm>
#include <cstring>

namespace kp {
namespace {

using boxstep::ColorPass;
using boxstep::FrameStage;
using boxstep::PlacedPart;
using boxstep::SolverTask;

bool none(Vector3 v) { return v.x == 0 && v.y == 0 && v.z == 0; }

bool sameInput(const PlacedPart& a, const PlacedPart& b)
{
    static_assert(offsetof(PlacedPart, fixed) == 23 * sizeof(Real)); // до флагов — одни числа, без пустот
    return std::memcmp(&a, &b, offsetof(PlacedPart, fixed)) == 0 && a.fixed == b.fixed && a.fast == b.fast && a.compound == b.compound;
}

} // namespace

struct ShapePairSearch::Changes {
    bool shapes = false, compound = false;
    void add(const Changes& other) { shapes |= other.shapes, compound |= other.compound; }
};

void ShapePairSearch::resize(const std::vector<Body>& bodies)
{
    size_t parts = 0;
    m_firstPart.resize(bodies.size() + 1);
    for (size_t i = 0; i < bodies.size(); ++i) {
        m_firstPart[i] = int(parts);
        if (bodies[i].shape) parts += size_t(bodies[i].partCount());
    }
    m_firstPart.back() = int(parts);
    m_layoutChanged = m_owners.size() != parts;
    m_owners.resize(parts, {-1, -1}), m_proxies.resize(parts), m_extent.resize(parts), m_parts.resize(parts), m_reach.resize(parts), m_traits.resize(parts), m_spun.resize(parts, 0);
    m_span.resize(bodies.size()), m_turned.resize(bodies.size()), m_fixtures.resize(bodies.size());
    m_same.assign(bodies.size(), 0), m_untouched.assign(bodies.size(), 0), m_reshaped.assign(bodies.size(), 0);
}

bool ShapePairSearch::parallelSearch() const
{
    return boxstep::pooled(m_neighbours.size(), boxstep::kParallelPairs) || boxstep::pooled(m_proxies.size(), boxstep::kParallelBodies);
}

// Форма части и её место в теле; ответ — сменились ли они.
bool ShapePairSearch::takeShape(size_t k, const Body& body, int id, int part)
{
    const std::pair<int, int> owner{id, part};
    const bool moved = m_owners[k] != owner;
    m_owners[k] = owner;
    const auto& shape = body.parts ? (*body.parts)[size_t(part)].shape : body.shape;
    Body& proxy = m_proxies[k];
    if (proxy.shape != shape) proxy.shape = shape; // без атомарного счёта ссылок у неизменной формы
    proxy.mass.inverseMass = body.mass.inverseMass;
    const Transform local = body.parts ? (*body.parts)[size_t(part)].placement : body.placed ? body.placement : Transform{};
    return m_extent[k].update(shape.get(), local) || moved;
}

void ShapePairSearch::takeReach(size_t k)
{
    const PlacedPart& part = m_parts[k];
    const Vector3 c = part.centre, frame = part.frame(part.axes), s = part.shift;
    const Real blur = part.turn + Real(3e-7) * (abs(c.x) + abs(c.y) + abs(c.z) + s.length()), pad = blur + (boxstep::kSpeculation + kContactDistance) / 2;
    m_reach[k] = {{float(c.x), float(c.y), float(c.z), 0}, {float(frame.x + pad), float(frame.y + pad), float(frame.z + pad), float(blur)}, {float(s.x), float(s.y), float(s.z), 0}};
}

void ShapePairSearch::halt(int body)
{
    for (int k = m_firstPart[size_t(body)]; k < m_firstPart[size_t(body) + 1]; ++k) {
        PlacedPart& part = m_parts[size_t(k)];
        part.shift = {}, part.turn = 0, part.fast = false, takeReach(size_t(k));
    }
}

// Поза части; motion — путь тела за кадр. Ответ — прежний ли до бита весь её вход в поиск.
bool ShapePairSearch::placePart(size_t k, const Body& body, int part, const PlacedPart& motion)
{
    const Transform pose = body.partPose(part);
    const Quaternion before = m_proxies[k].orientation;
    m_proxies[k].position = pose.position, m_proxies[k].orientation = pose.orientation;
    const ConvexHull* hull = m_proxies[k].shape ? m_proxies[k].shape->hull() : nullptr;
    const Vector3* half = hull ? hull->boxHalf() : nullptr;
    PlacedPart placed = motion;
    placed.centre = pose.position, placed.arm = pose.position - body.position;
    placed.axes[0] = pose.direction({1, 0, 0}), placed.axes[1] = pose.direction({0, 1, 0}), placed.axes[2] = pose.direction({0, 0, 1});
    placed.half = half ? *half : Vector3{};
    placed.radius = half ? half->length() : m_proxies[k].boundingRadius();
    const Traits traits{body.filter, float(body.friction), float(body.restitution), body.isStatic()};
    const bool same = sameInput(placed, m_parts[k]) && traits == m_traits[k];
    // Тело вращения от поворота вокруг своей оси не меняется. Рельеф меряет соседа в своих осях (OnFacet::spare) — и дальше своего края.
    constexpr Real kBeside = Real(1e4); // м
    const Real arm = m_extent[k].core.facet ? kBeside : placed.radius;
    if (!same) m_spun[k] += arm * (hull ? rotationChord(pose.orientation, before) : (placed.axes[1] - m_parts[k].axes[1]).length());
    m_parts[k] = placed, m_traits[k] = traits;
    if (!same) takeReach(k);
    return same;
}

// Тело без массы, которое ничто не двигает, — то же и там же, где в прошлом кадре: у рельефа тысячи частей, и их записи прежние.
bool ShapePairSearch::standsFixed(int id, const Body& body)
{
    Fixture& before = m_fixtures[size_t(id)];
    const bool fixed = body.isStatic() && !isDriven(body);
    if (!fixed) {
        if (before.shape || before.parts) before = {};
        return false;
    }
    if (!m_layoutChanged && m_owners[size_t(m_firstPart[size_t(id)])] == std::pair(id, 0) && before.holds(body)) return true;
    before.take(body);
    return false;
}

Real ShapePairSearch::swing(int body, const Body& at, Vector3 turn) const
{
    const Extent& part = m_extent[size_t(m_firstPart[size_t(body)])];
    if (part.core.hull || at.parts) return boxstep::turnReach(at.orientation.rotateInverse(turn), m_span[size_t(body)].half).length();
    const Vector3 arm = at.orientation.rotate(part.local.position), axis = at.orientation.rotate(part.local.orientation.rotate({0, 1, 0}));
    return turn.cross(arm).length() + sqrt(part.core.half * part.core.half + part.core.rim * part.core.rim) * turn.cross(axis).length();
}

void ShapePairSearch::placeBody(int id, const Body& body, const boxstep::BodyState& state, Real dt, Changes& changes)
{
    const size_t i = size_t(id), first = size_t(m_firstPart[i]), end = size_t(m_firstPart[i + 1]);
    if (first == end) return;
    if (standsFixed(id, body)) {
        m_turned[i] = {}, m_same[i] = 1, m_untouched[i] = none(body.force) && none(body.torque), changes.compound |= body.parts != nullptr;
        return;
    }
    bool reshaped = false;
    for (size_t k = first; k < end; ++k) reshaped |= takeShape(k, body, id, int(k - first));
    if (reshaped) {
        Span span;
        for (size_t k = first; k < end; ++k) {
            const Vector3 b = m_extent[k].bounds;
            span.half = {std::max(span.half.x, b.x), std::max(span.half.y, b.y), std::max(span.half.z, b.z)};
            span.inner = std::min(span.inner, m_extent[k].inner), span.outer = std::max(span.outer, m_extent[k].outer);
        }
        m_span[i] = span;
    }
    PlacedPart motion;
    motion.fixed = body.isStatic() && !isDriven(body), motion.compound = body.parts != nullptr;
    if (!motion.fixed) {
        Vector3 v = real(state.v), w = real(state.w);
        if (isForced(body)) v += dt * body.mass.inverseMass * body.force, w += dt * inverseInertiaTimes(body, body.torque); // больше к концу кадра не наберёт
        motion.shift = dt * v, motion.turn = swing(id, body, dt * w);
        motion.fast = !body.isStatic() && motion.shift.length() + motion.turn > boxstep::kFastShare * m_span[i].inner;
    }
    const Quaternion before = m_proxies[first].orientation;
    bool same = !reshaped;
    for (size_t k = first; k < end; ++k) same &= placePart(k, body, int(k - first), motion);
    if (!m_layoutChanged)
        for (size_t k = first; k < end && !same; ++k) m_tree.update(int(k), m_proxies[k]);
    m_turned[i] = m_proxies[first].orientation * before.conjugate();
    m_reshaped[i] = reshaped, m_same[i] = same;
    m_untouched[i] = same && none(motion.shift) && none(real(state.w)) && none(body.force) && none(body.torque) && !isDriven(body);
    changes.shapes |= reshaped, changes.compound |= motion.compound;
}

void ShapePairSearch::updateShapes(const std::vector<Body>& bodies, const BodyStates& states, Real dt, SolverTask* task)
{
    resize(bodies);
    const bool parallel = task && boxstep::pooled(m_proxies.size(), boxstep::kParallelBodies);
    constexpr size_t kBlocks = 32;
    const size_t grain = parallel ? (bodies.size() + kBlocks - 1) / kBlocks : std::max(bodies.size(), size_t(1));
    std::array<Changes, kBlocks> changes{};
    const auto place = [&](size_t block) {
        Changes mine;
        for (size_t i = block * grain; i < std::min((block + 1) * grain, bodies.size()); ++i) placeBody(int(i), bodies[i], states[i], dt, mine);
        changes[block] = mine;
    };
    if (parallel) ColorPass{task}.jobs(FrameStage::shapes, (bodies.size() + grain - 1) / grain, place);
    else place(0);
    Changes total;
    for (const Changes& block : changes) total.add(block);
    m_compound = total.compound;
    if (!total.shapes && !m_layoutChanged) return;
    m_tree.reset(m_proxies, m_owners);
    m_neighbours.clear();
}

} // namespace kp
