#include "ConeMath.h"

#include <algorithm>
#include <limits>

namespace kp {

namespace {

constexpr Real kThin = Real(1e-5); // доля плеча: зазор тоньше — касание; дрожь округления в позах силой не становится

// Суммы по точкам: строка i — a_i b + c_i d.
inline void outer(const Lanes3& a, const Lanes3& b, const Lanes3& c, const Lanes3& d, Lanes (&to)[3]) {
    to[0] = sums(a.x * b + c.x * d), to[1] = sums(a.y * b + c.y * d), to[2] = sums(a.z * b + c.z * d);
}

// (r · s) − s rᵀ по точкам — сумма (r × e)(s × e)ᵀ по трём осям e; less — это −s.
inline void crossed(const Lanes3& r, const Lanes3& s, const Lanes3& less, Lanes (&to)[3]) {
    const Lanes x = r.x * s.x, y = r.y * s.y, z = r.z * s.z;
    to[0] = sums({y + z, less.x * r.y, less.x * r.z}), to[1] = sums({less.y * r.x, x + z, less.y * r.z}), to[2] = sums({less.z * r.x, less.z * r.y, x + y});
}

} // namespace

void ConeSystem::clear() {
    bodies.clear(), patches.clear(), points.clear();
    kept = fits = pure = false, softness = 0;
}

void ConeSystem::build(Real h) {
    substep = h, softness = 0, kept = fits = pure = false;
    const int count = int(bodies.size());
    for (ConeBody& body : bodies) body.lightness = 1 / body.mass, body.touches = body.radius = 0;
    BodyMatrix::Pairs links;
    links.reserve(patches.size());
    for (ConePatch& p : patches) {
        if (p.a < 0) p.a = count;
        if (p.b < 0) p.b = count;
        if (p.a < count && p.b < count) links.push_back(std::minmax({p.a, p.b}));
    }
    std::sort(links.begin(), links.end()), links.erase(std::unique(links.begin(), links.end()), links.end());
    velocity.assign(size_t(count) + 1, Twist{}), step.assign(size_t(count) + 1, Twist{}), points.resize(patches.size());
    if (patches.empty()) return; // тела летят
    for (size_t i = 0; i < patches.size(); ++i) {
        ConePatch& p = patches[i];
        ConePoints& c = points[i];
        if (p.a < count && p.b < count) c.link = size_t(std::lower_bound(links.begin(), links.end(), std::pair<int, int>(std::minmax({p.a, p.b}))) - links.begin());
        for (int k = 0; k < p.count; ++k) c.live[k] = 1;
        for (const int body : {p.a, p.b})
            if (body < count) bodies[size_t(body)].touches += Real(p.count);
    }
    m_matrix.build(count, links);
    for (size_t i = 0; i < patches.size(); ++i)
        if (patches[i].a < count && patches[i].b < count) points[i].rowIsB = m_matrix.firstIsRow(points[i].link) != (patches[i].a < patches[i].b);
    weigh();
}

Real ConeSystem::fastest(const StepArray<Twist>& v) const {
    Real most = 0;
    for (size_t b = 0; b < bodies.size(); ++b) most = std::max(most, sum(v[b].linear * v[b].linear + (bodies[b].radius * bodies[b].radius) * v[b].angular * v[b].angular));
    return sqrt(8 * most);
}

// Масса точки — обратное трети следа её блока J M⁻¹ Jᵀ; у плеча r след поворотной части не больше |r|² tr I⁻¹ — этого для меры хватает.
void ConeSystem::weigh() {
    for (size_t i = 0; i < patches.size(); ++i) {
        const ConePatch& p = patches[i];
        ConePoints& c = points[i];
        Lanes inverse = all(1) - c.live, crowded = inverse;
        Real shortest = std::numeric_limits<Real>::infinity();
        const auto add = [&](int body, const Lanes3& arm) {
            if (body == int(bodies.size())) return;
            ConeBody& of = bodies[size_t(body)];
            const Lanes reach = dot(arm, arm), own = all(of.lightness) + ((of.inverseInertia[0][0] + of.inverseInertia[1][1] + of.inverseInertia[2][2]) / 3) * reach;
            inverse += own, crowded += of.touches * own;
            of.radius = std::max(of.radius, sqrt(largest(reach))), shortest = std::min(shortest, sqrt(largest(reach)));
        };
        add(p.a, p.armA), add(p.b, p.armB);
        c.mass = c.live / inverse, c.inverse = c.live * inverse, c.split = inverse / crowded, c.thin = c.live * (kThin * shortest);
    }
    soften(kHard);
}

void ConeSystem::soften(Real to) {
    if (softness == to) return;
    softness = to, kept = fits = false;
    for (ConePoints& c : points) c.stiffness = c.mass * (1 / to);
}

void ConeSystem::solve() {
    m_matrix.solve(step), step.back() = {};
}

void ConeSystem::addMasses() {
    m_matrix.clear();
    for (size_t b = 0; b < bodies.size(); ++b) {
        BodyMatrix::Block& own = m_matrix.diagonal(int(b));
        const Real m = bodies[b].mass;
        own = BodyMatrix::Block{};
        own.rows[0].linear = Lanes{m, 0, 0, 0}, own.rows[1].linear = Lanes{0, m, 0, 0}, own.rows[2].linear = Lanes{0, 0, m, 0};
        for (int k = 0; k < 3; ++k) own.rows[3 + k].angular = bodies[b].inertia[k];
    }
}

// Вклад площадки в блоки тел — Σ γ W Wᵀ, W = (D, r × D) — импульс телу от единичного вдоль D в точке r; у блока пары знак обратный.
// У держащей точки D — все три оси: блоки — из сумм ρ, ρ r и ρ r rᵀ.
void ConeSystem::addHeld(const ConePatch& p, const ConePoints& c) {
    const Lanes g = c.built * c.stiffness, less = -g;
    const int still = int(bodies.size());
    const Lanes signs[3] = {{1, 1, -1, 1}, {-1, 1, 1, 1}, {1, -1, 1, 1}}, units[3] = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}};
    Lanes force[3], coupleA[3], coupleB[3], turn[3];
    const auto side = [&](int body, const Lanes3& arm, Lanes (&couple)[3]) {
        const Lanes3 pull = g * arm;
        const Lanes r = sums(pull, g), total = all(r[3]);
        couple[0] = signs[0] * Lanes{0, r[2], r[1], 0}, couple[1] = signs[1] * Lanes{r[2], 0, r[0], 0}, couple[2] = signs[2] * Lanes{r[1], r[0], 0, 0};
        crossed(arm, pull, less * arm, turn);
        BodyMatrix::Block& own = m_matrix.diagonal(body);
        for (int k = 0; k < 3; ++k) force[k] = total * units[k], own.rows[k].linear += force[k], own.rows[k].angular += couple[k], own.rows[3 + k].angular += turn[k];
    };
    if (p.a != still) side(p.a, p.armA, coupleA);
    if (p.b != still) side(p.b, p.armB, coupleB);
    if (p.a == still || p.b == still) return;
    const Lanes (&row)[3] = c.rowIsB ? coupleB : coupleA, (&column)[3] = c.rowIsB ? coupleA : coupleB;
    const Lanes3 &armRow = c.rowIsB ? p.armB : p.armA, &armColumn = c.rowIsB ? p.armA : p.armB;
    crossed(armRow, g * armColumn, less * armColumn, turn);
    BodyMatrix::Block& pair = m_matrix.link(c.link);
    for (int k = 0; k < 3; ++k) pair.rows[k].linear -= force[k], pair.rows[k].angular -= column[k], pair.rows[3 + k].linear += row[k], pair.rows[3 + k].angular -= turn[k];
}

// У точки на поверхности конуса D — его образующая g и поперёк скольжения h.
void ConeSystem::addSloped(const ConePatch& p, const ConePoints& c, const ConeSlope& slope) {
    const Lanes pull = c.stiffness * slope.along, aside = c.stiffness * slope.across;
    const Lanes3 g = toWorld(p, {slope.up, slope.lift * slope.c, slope.lift * slope.s}), h = toWorld(p, {Lanes{}, -slope.s, slope.c}), forceG = pull * g, forceH = aside * h;
    const int still = int(bodies.size());
    Lanes force[3], coupleA[3], coupleB[3], turn[3];
    outer(forceG, g, forceH, h, force);
    const auto side = [&](int body, const Lanes3& arm, Lanes (&couple)[3]) {
        const Lanes3 momentG = cross(arm, g), momentH = cross(arm, h);
        outer(forceG, momentG, forceH, momentH, couple), outer(pull * momentG, momentG, aside * momentH, momentH, turn);
        BodyMatrix::Block& own = m_matrix.diagonal(body);
        for (int k = 0; k < 3; ++k) own.rows[k].linear += force[k], own.rows[k].angular += couple[k], own.rows[3 + k].angular += turn[k];
    };
    if (p.a != still) side(p.a, p.armA, coupleA);
    if (p.b != still) side(p.b, p.armB, coupleB);
    if (p.a == still || p.b == still) return;
    const Lanes (&row)[3] = c.rowIsB ? coupleB : coupleA, (&column)[3] = c.rowIsB ? coupleA : coupleB;
    const Lanes3 &armRow = c.rowIsB ? p.armB : p.armA, &armColumn = c.rowIsB ? p.armA : p.armB;
    outer(pull * cross(armRow, g), cross(armColumn, g), aside * cross(armRow, h), cross(armColumn, h), turn);
    BodyMatrix::Block& pair = m_matrix.link(c.link);
    for (int k = 0; k < 3; ++k) {
        pair.rows[k].linear -= force[k], pair.rows[k].angular -= column[k];
        pair.rows[3 + k].linear -= Lanes{row[0][k], row[1][k], row[2][k], 0}, pair.rows[3 + k].angular -= turn[k];
    }
}

void ConeSystem::factorHeld() {
    addMasses();
    for (size_t i = 0; i < patches.size(); ++i) {
        points[i].built = points[i].grip;
        if (any(points[i].built > Lanes{})) addHeld(patches[i], points[i]);
    }
    m_matrix.factor(), pure = fits = kept = true;
}

void ConeSystem::begin() {
    addMasses(), pure = true, slopes.resize(patches.size());
}

void ConeSystem::add(size_t i, Real among) {
    const ConePatch& p = patches[i];
    ConePoints& c = points[i];
    c.built = c.holds;
    if (any(c.holds > Lanes{})) addHeld(p, c);
    if (c.act != ConePoints::Act::slides) return;
    slopes[i] = among < 1 ? eased(c.slope, among * c.own) : c.slope, pure = false;
    addSloped(p, c, slopes[i]);
}

void ConeSystem::factor() {
    m_matrix.factor(), kept = true, fits = false;
}

} // namespace kp
