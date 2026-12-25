// A1 плана docs/reports/gpu-avbd-plan-2026-11-25.md: решатель AVBD (kernels/BlockDescent.h) на CPU в double на сценах с
// точным ответом — куб на полу, брусок на наклоне, тяжёлый куб на лёгких, колонны. Допуски записаны до прогона (H123,
// validation/attempts.jsonl); код выхода — число проваленных проверок. Шаг Ньютона — сразу по всем телам сопряжёнными
// градиентами (H126); KP_GLOBAL=0 — по телам по порядку номеров, Гаусс — Зейдель, как в статье. Точки — все точки
// площадки (clipFaces), без сокращения до четырёх.
// Ключи: KP_ITERATIONS (4, и ещё проход послестабилизации), KP_BETA (1/м), KP_STIFFNESS_START (доля m/Δt²);
// KP_GLOBAL (1), KP_CG_ITERATIONS (30) — предел итераций сопряжённых градиентов на шаг, KP_LOAD_SLACK (м).
// Сырые строки для рисунков (validation/studies/gpu_avbd.ps1): KP_JSON=1 — проверки строками JSON, KP_SERIES=heavy|column100 —
// ряд по кадрам этой сцены (перекрытие кадра и высота верхнего тела); KP_LABEL — подпись варианта в строках.

#include "kernels/BlockDescent.h"

#include <body/Body.h>
#include <collision/ContactPair.h>
#include <collision/narrowphase/HullVsHullAlgorithm.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace kp::gpu {
namespace {

constexpr Real kStep = Real(1) / 60, kGravity = Real(9.81), kMargin = Real(0.02); // с, м/с², м
constexpr Real kStickReach = Real(0.01); // м: дальше точки не держатся трением покоя (как STICK_THRESH у авторов)

// Тело прибора: форма и масса — Body; поза и скорости — свои. start — поза начала кадра, inertial — поза без связей (y).
struct Solid {
    Body body;
    Vector3 position, velocity, spin, previousVelocity, startPosition, inertialPosition;
    Quaternion orientation, startOrientation, inertialOrientation;
    Real friction;
    bool fixed() const { return body.mass.inverseMass == 0; }
    Real mass() const { return fixed() ? Real(0) : 1 / body.mass.inverseMass; }
    Motion moved() const { return motionBetween(position, orientation, startPosition, startOrientation); }
};

// Пара с точками кадра; local* и stuck — точки в осях тел и трение покоя: держалась ли точка трением в прошлом кадре.
struct Pair {
    int a, b;
    ContactBasis basis;
    Real friction, scale; // scale — m/Δt² большей подвижной массы пары, Н/м
    std::vector<PointConstraint> points;
    std::vector<Vector3> localA, localB;
    std::vector<bool> stuck;
};

struct World {
    std::vector<Solid> solids;
    std::vector<Pair> pairs;
    std::vector<std::vector<int>> pairsOf; // пары каждого тела
    DescentSettings settings;
    int iterations = 4;
    Real deepest = 0; // наибольшее перекрытие в начале кадров с последнего сброса, м
    bool global = true;        // KP_GLOBAL
    int cgLimit = 30;          // KP_CG_ITERATIONS
    long cgUsed = 0, steps = 0; // итераций сопряжённых градиентов и шагов Ньютона — для средней цены шага
};

Real setting(const char* key, Real fallback) {
    const char* value = std::getenv(key);
    return value ? Real(std::atof(value)) : fallback;
}

void add(World& w, Vector3 half, Real density, Vector3 position, Quaternion orientation = {}, Real friction = Real(0.6)) {
    Solid s{Body::box(half, density), {}, {}, {}, {}, position, position, orientation, orientation, orientation, friction};
    s.position = position;
    w.solids.push_back(s);
}

// Точка площадки: плечи, C в начале кадра, λ и k — из прошлого кадра по номеру точки (тёплый старт), иначе с нуля. Точка,
// державшаяся трением покоя, сохраняет прошлые точки в осях тел — тогда C по касательным копит проскальзывание.
void addContactPoint(const World& w, const ContactPoint& q, const Pair* before, Pair& out) {
    const Solid &A = w.solids[size_t(out.a)], &B = w.solids[size_t(out.b)];
    PointConstraint p{};
    p.id = q.id;
    Vector3 localA = A.orientation.rotateInverse(q.onA - A.position), localB = B.orientation.rotateInverse(q.onB - B.position);
    bool stuck = false;
    for (size_t k = 0; before && k < before->points.size(); ++k)
        if (before->points[k].id == q.id) {
            p = before->points[k], stuck = before->stuck[k];
            if (stuck) localA = before->localA[k], localB = before->localB[k];
        }
    warmStart(p, out.scale, w.settings);
    p.armA = A.orientation.rotate(localA), p.armB = B.orientation.rotate(localB);
    const Vector3 gap = (B.position + p.armB) - (A.position + p.armA);
    for (int r = 0; r < 3; ++r) p.start[r] = out.basis.axis[r].dot(gap);
    out.points.push_back(p), out.localA.push_back(localA), out.localB.push_back(localB), out.stuck.push_back(stuck);
}

const Pair* previousPair(const std::vector<Pair>& old, int a, int b) {
    for (const Pair& p : old)
        if (p.a == a && p.b == b) return &p;
    return nullptr;
}

// Пары кадра: все пары тел, у которых хоть одно подвижно, а охватывающие шары с запасом пересеклись.
void findContacts(World& w) {
    const std::vector<Pair> old = std::move(w.pairs);
    w.pairs.clear(), w.pairsOf.assign(w.solids.size(), {});
    for (int a = 0; a < int(w.solids.size()); ++a)
        for (int b = a + 1; b < int(w.solids.size()); ++b) {
            const Solid &A = w.solids[size_t(a)], &B = w.solids[size_t(b)];
            const Real reach = A.body.shape->boundingRadius() + B.body.shape->boundingRadius() + kMargin;
            if ((A.fixed() && B.fixed()) || (A.position - B.position).lengthSquare() > reach * reach) continue;
            const ContactManifold m = HullVsHullAlgorithm::clipFaces(*A.body.shape->hull(), {A.position, A.orientation}, *B.body.shape->hull(),
                                                                     {B.position, B.orientation}, kMargin, kContactDistance);
            if (m.count == 0) continue;
            Pair pair{a, b, ContactBasis::of(m.normal), std::sqrt(A.friction * B.friction), std::max(A.mass(), B.mass()) / (kStep * kStep), {}, {}, {}, {}};
            for (int k = 0; k < m.count; ++k) {
                addContactPoint(w, m.points[size_t(k)], previousPair(old, a, b), pair);
                w.deepest = std::max(w.deepest, -m.points[size_t(k)].separation);
            }
            w.pairsOf[size_t(a)].push_back(int(w.pairs.size())), w.pairsOf[size_t(b)].push_back(int(w.pairs.size())), w.pairs.push_back(pair);
        }
}

// Начало кадра (алгоритм 1, строки 3–4): y = x + Δt v + Δt² g; начальное x — с долей тяжести по прошлому ускорению
// (адаптивное начало VBD).
void beginFrame(World& w) {
    const Vector3 down{0, -kGravity, 0};
    for (Solid& s : w.solids) {
        s.startPosition = s.position, s.startOrientation = s.orientation;
        if (s.fixed()) continue;
        s.inertialPosition = s.position + kStep * s.velocity + (kStep * kStep) * down, s.inertialOrientation = s.orientation;
        Vector3 unused = s.position;
        advance(unused, s.inertialOrientation, {{}, kStep * s.spin});
        const Real along = -((Real(1) / kStep) * (s.velocity - s.previousVelocity)).y / kGravity;
        const Real share = std::clamp(along, Real(0), Real(1));
        s.position = s.position + kStep * s.velocity + (share * kStep * kStep) * down, s.orientation = s.inertialOrientation;
    }
}

// Шаг тела i (алгоритм 1, строки 10–20): система 6×6 по всем его точкам при неподвижных соседях; keep — доля ошибки начала кадра.
void solveBody(World& w, int i, Real keep) {
    Solid& s = w.solids[size_t(i)];
    const Vector3 inertia{1 / s.body.mass.inverseInertia.x, 1 / s.body.mass.inverseInertia.y, 1 / s.body.mass.inverseInertia.z};
    BodySystem system;
    system.begin(1 / s.body.mass.inverseMass, worldInertiaOf(s.startOrientation, inertia), 1 / (kStep * kStep),
                 motionBetween(s.position, s.orientation, s.inertialPosition, s.inertialOrientation));
    for (int k : w.pairsOf[size_t(i)]) {
        const Pair& pair = w.pairs[size_t(k)];
        const Motion a = w.solids[size_t(pair.a)].moved(), b = w.solids[size_t(pair.b)].moved();
        for (const PointConstraint& p : pair.points) addPoint(system, p, pair.basis, a, b, keep, pair.friction, pair.a == i);
    }
    advance(s.position, s.orientation, system.step());
}

// Конец кадра: v = (x − xᵗ)/Δt (BDF1); точка держится трением покоя, если сила трения внутри круга и сдвиг мал.
void endFrame(World& w) {
    for (Solid& s : w.solids) {
        if (s.fixed()) continue;
        const Motion d = s.moved();
        s.previousVelocity = s.velocity, s.velocity = (Real(1) / kStep) * d.linear, s.spin = (Real(1) / kStep) * d.angular;
    }
    for (Pair& pair : w.pairs)
        for (size_t k = 0; k < pair.points.size(); ++k) {
            const PointConstraint& p = pair.points[k];
            const Real friction = std::hypot(p.lambda[1], p.lambda[2]), slip = std::hypot(p.start[1], p.start[2]);
            pair.stuck[k] = friction < -pair.friction * p.lambda[0] && slip < kStickReach;
        }
}

// --- H126: шаг Ньютона сразу по всем телам. H = блоки тел (система AVBD тела: M/Δt² и k̃ Jᵀ J своих строк) + связи двух
// подвижных тел строки (k̃ J_aᵀ J_b); g — градиенты блоков. ---

Real dot(const Motion& a, const Motion& b) { return a.linear.dot(b.linear) + a.angular.dot(b.angular); }
Motion plus(const Motion& a, Real s, const Motion& b) { return {a.linear + s * b.linear, a.angular + s * b.angular}; }

// Связь двух подвижных тел строкой: вне диагонали H — k̃ J_aᵀ J_b.
struct Coupling {
    int a, b;
    Row onA, onB;
    Real stiffness;
};

struct GlobalSystem {
    std::vector<BodySystem> blocks; // по телам; у неподвижных пустые
    std::vector<Coupling> couplings;
};

GlobalSystem assemble(const World& w, Real keep) {
    GlobalSystem g;
    g.blocks.resize(w.solids.size());
    for (size_t i = 0; i < w.solids.size(); ++i) {
        const Solid& s = w.solids[i];
        if (s.fixed()) continue;
        const Vector3 inertia{1 / s.body.mass.inverseInertia.x, 1 / s.body.mass.inverseInertia.y, 1 / s.body.mass.inverseInertia.z};
        g.blocks[i].begin(s.mass(), worldInertiaOf(s.startOrientation, inertia), 1 / (kStep * kStep),
                          motionBetween(s.position, s.orientation, s.inertialPosition, s.inertialOrientation));
    }
    for (const Pair& pair : w.pairs) {
        const Solid &A = w.solids[size_t(pair.a)], &B = w.solids[size_t(pair.b)];
        const Motion a = A.moved(), b = B.moved();
        for (const PointConstraint& p : pair.points) {
            Real c[3], f[3], hessian[3];
            bool inside[3];
            constraintOf(p, pair.basis, a, b, keep, c), forcesOf(p, c, pair.friction, f, inside, hessian);
            for (int r = 0; r < 3; ++r) {
                const Row onA = Row::of(-pair.basis.axis[r], p.armA), onB = Row::of(pair.basis.axis[r], p.armB);
                if (!A.fixed()) g.blocks[size_t(pair.a)].add(onA, hessian[r], f[r]);
                if (!B.fixed()) g.blocks[size_t(pair.b)].add(onB, hessian[r], f[r]);
                if (!A.fixed() && !B.fixed() && hessian[r] > 0) g.couplings.push_back({pair.a, pair.b, onA, onB, hessian[r]});
            }
        }
    }
    return g;
}

// H v блока тела (нижний треугольник 6×6).
Motion blockTimes(const BodySystem& s, const Motion& v) {
    const Real x[6] = {v.linear.x, v.linear.y, v.linear.z, v.angular.x, v.angular.y, v.angular.z};
    Real y[6] = {};
    for (int r = 0; r < 6; ++r)
        for (int c = 0; c <= r; ++c) {
            const Real h = s.h[BodySystem::at(r, c)];
            y[r] += h * x[c];
            if (r != c) y[c] += h * x[r];
        }
    return {{y[0], y[1], y[2]}, {y[3], y[4], y[5]}};
}

// Блок тела⁻¹ · r — предобусловливание (BodySystem::step отвечает −H⁻¹ g).
Motion blockSolve(BodySystem s, const Motion& r) {
    const Real g[6] = {-r.linear.x, -r.linear.y, -r.linear.z, -r.angular.x, -r.angular.y, -r.angular.z};
    std::copy(g, g + 6, s.g);
    return s.step();
}

std::vector<Motion> times(const World& w, const GlobalSystem& g, const std::vector<Motion>& v) {
    std::vector<Motion> out(v.size());
    for (size_t i = 0; i < v.size(); ++i)
        if (!w.solids[i].fixed()) out[i] = blockTimes(g.blocks[i], v[i]);
    for (const Coupling& c : g.couplings) {
        out[size_t(c.a)] = plus(out[size_t(c.a)], c.stiffness * c.onB.times(v[size_t(c.b)]), {c.onA.linear, c.onA.angular});
        out[size_t(c.b)] = plus(out[size_t(c.b)], c.stiffness * c.onA.times(v[size_t(c.a)]), {c.onB.linear, c.onB.angular});
    }
    return out;
}

Real dotAll(const std::vector<Motion>& a, const std::vector<Motion>& b) {
    Real sum = 0;
    for (size_t i = 0; i < a.size(); ++i) sum += dot(a[i], b[i]);
    return sum;
}

// H Δx = −g сопряжёнными градиентами с блочным предобусловливанием; до cgLimit итераций или невязки 10⁻⁶ начальной.
std::vector<Motion> conjugateGradients(World& w, const GlobalSystem& g) {
    const size_t n = w.solids.size();
    std::vector<Motion> x(n), r(n), z(n), p(n);
    for (size_t i = 0; i < n; ++i)
        if (!w.solids[i].fixed()) {
            r[i] = {{-g.blocks[i].g[0], -g.blocks[i].g[1], -g.blocks[i].g[2]}, {-g.blocks[i].g[3], -g.blocks[i].g[4], -g.blocks[i].g[5]}};
            z[i] = blockSolve(g.blocks[i], r[i]);
        }
    p = z;
    Real rz = dotAll(r, z);
    const Real enough = rz * Real(1e-12);
    for (int k = 0; k < w.cgLimit && rz > enough && rz > 0; ++k, ++w.cgUsed) {
        const std::vector<Motion> hp = times(w, g, p);
        const Real alpha = rz / dotAll(p, hp);
        for (size_t i = 0; i < n; ++i) x[i] = plus(x[i], alpha, p[i]), r[i] = plus(r[i], -alpha, hp[i]);
        for (size_t i = 0; i < n; ++i)
            if (!w.solids[i].fixed()) z[i] = blockSolve(g.blocks[i], r[i]);
        const Real next = dotAll(r, z);
        for (size_t i = 0; i < n; ++i) p[i] = plus(z[i], next / rz, p[i]);
        rz = next;
    }
    ++w.steps;
    return x;
}

void solveGlobal(World& w, Real keep) {
    const std::vector<Motion> step = conjugateGradients(w, assemble(w, keep));
    for (size_t i = 0; i < w.solids.size(); ++i)
        if (!w.solids[i].fixed()) advance(w.solids[i].position, w.solids[i].orientation, step[i]);
}

void solveBodies(World& w, Real keep) {
    if (w.global) return solveGlobal(w, keep);
    for (int i = 0; i < int(w.solids.size()); ++i)
        if (!w.solids[size_t(i)].fixed()) solveBody(w, i, keep);
}

// Кадр: итерации без ошибки начала кадра, скорость, проход послестабилизации с полной ошибкой.
void step(World& w) {
    findContacts(w), beginFrame(w);
    for (int n = 0; n < w.iterations; ++n) {
        solveBodies(w, 0);
        for (Pair& pair : w.pairs) {
            const Motion a = w.solids[size_t(pair.a)].moved(), b = w.solids[size_t(pair.b)].moved();
            for (PointConstraint& p : pair.points) updateDual(p, pair.basis, a, b, pair.friction, pair.scale, w.settings);
        }
    }
    endFrame(w), solveBodies(w, 1);
}

World world() {
    World w;
    w.iterations = int(setting("KP_ITERATIONS", 4));
    w.settings.beta = setting("KP_BETA", w.settings.beta);
    w.settings.stiffnessStart = setting("KP_STIFFNESS_START", w.settings.stiffnessStart);
    w.global = setting("KP_GLOBAL", 1) != 0, w.cgLimit = int(setting("KP_CG_ITERATIONS", 30));
    w.settings.loadSlack = setting("KP_LOAD_SLACK", w.settings.loadSlack);
    return w;
}

int failures = 0;
const char* const kLabel = std::getenv("KP_LABEL") ? std::getenv("KP_LABEL") : "";
const char* const kSeries = std::getenv("KP_SERIES");
const bool kJson = std::getenv("KP_JSON") != nullptr;

void check(const char* key, const char* what, Real value, Real low, Real high, const char* unit) {
    const bool ok = value >= low && value <= high;
    failures += !ok;
    if (kJson)
        std::printf("{\"label\":\"%s\",\"check\":\"%s\",\"value\":%.6g,\"low\":%g,\"high\":%g,\"ok\":%s}\n", kLabel, key, double(value), double(low),
                    double(high), ok ? "true" : "false");
    else std::printf("  %-58s %10.4f %s  [%g … %g]  %s\n", what, value, unit, low, high, ok ? "да" : "НЕТ");
}

// Наибольший уход вбок и наибольшее перекрытие тел от кадра from до кадра to (перекрытие — только с кадра from).
struct Outcome {
    Real deepest, drift;
};

// scene — ключ сцены для KP_SERIES: ряд пишется, если ключи совпали.
Outcome run(World& w, int from, int to, const char* scene) {
    std::vector<Vector3> start;
    for (const Solid& s : w.solids) start.push_back(s.position);
    const bool series = kSeries && std::strcmp(kSeries, scene) == 0;
    Real worst = 0;
    for (int frame = 1; frame <= to; ++frame) {
        w.deepest = 0, step(w);
        if (frame >= from) worst = std::max(worst, w.deepest);
        if (series)
            std::printf("{\"label\":\"%s\",\"scene\":\"%s\",\"frame\":%d,\"overlap_mm\":%.6g,\"top_m\":%.9g}\n", kLabel, scene, frame,
                        1000 * double(w.deepest), double(w.solids.back().position.y));
    }
    Real drift = 0;
    for (size_t i = 0; i < w.solids.size(); ++i) drift = std::max(drift, std::hypot(w.solids[i].position.x - start[i].x, w.solids[i].position.z - start[i].z));
    return {worst, drift};
}

void floorOf(World& w) { add(w, {5, Real(0.5), 5}, 0, {0, Real(-0.5), 0}); }

void column(int count, Real seconds, bool strict) {
    World w = world();
    floorOf(w);
    for (int k = 0; k < count; ++k) add(w, {Real(0.05), Real(0.05), Real(0.05)}, 1000, {0, Real(0.05) + Real(0.1) * k, 0});
    char scene[32], overlap[48], drift[48], cg[48];
    std::snprintf(scene, sizeof scene, "column%d", count), std::snprintf(overlap, sizeof overlap, "%s_overlap_mm", scene);
    std::snprintf(drift, sizeof drift, "%s_drift_mm", scene), std::snprintf(cg, sizeof cg, "%s_cg_per_step", scene);
    const Outcome o = run(w, int(seconds * 30), int(seconds * 60), scene);
    std::printf("колонна из %d кубов по 1 кг, %.0f с:\n", count, double(seconds));
    check(overlap, "перекрытие во второй половине, мм", 1000 * o.deepest, 0, strict ? Real(0.5) : Real(1e9), "мм");
    check(drift, "уход вбок, мм", 1000 * o.drift, 0, strict ? Real(0.01) : Real(1e9), "мм");
    check(cg, "итераций сопряжённых градиентов на шаг Ньютона", Real(w.cgUsed) / Real(std::max(w.steps, 1L)), 0, Real(1e9), "");
}

void heavy() {
    World w = world();
    floorOf(w);
    for (int k = 0; k < 5; ++k) add(w, {Real(0.05), Real(0.05), Real(0.05)}, 1000, {0, Real(0.05) + Real(0.1) * k, 0});
    add(w, {Real(0.05), Real(0.05), Real(0.05)}, Real(1e6), {0, Real(0.55), 0});
    const Outcome o = run(w, 1, 120, "heavy");
    std::printf("куб в 1000 кг на пяти кубах по 1 кг, 2 с:\n");
    check("heavy_overlap_mm", "перекрытие за всё время, мм", 1000 * o.deepest, 0, 1, "мм");
    check("heavy_center_m", "высота центра тяжёлого куба, м", w.solids.back().position.y, Real(0.54), Real(0.56), "м");
    check("heavy_cg_per_step", "итераций сопряжённых градиентов на шаг Ньютона", Real(w.cgUsed) / Real(std::max(w.steps, 1L)), 0, Real(1e9), "");
}

// Брусок на наклоне angle (рад) с трением μ у обоих тел: скорость вдоль склона на 0,5 и 1,5 с.
Real slide(Real angle, Real mu, Real& moved) {
    World w = world();
    const Quaternion tilt = Quaternion::fromRotationVector({0, 0, angle});
    add(w, {2, Real(0.1), 1}, 0, {}, tilt, mu);
    add(w, {Real(0.05), Real(0.05), Real(0.05)}, 1000, tilt.rotate({0, Real(0.15), 0}), tilt, mu);
    const Vector3 downhill = tilt.rotate({-1, 0, 0}), start = w.solids.back().position;
    Real early = 0, late = 0;
    for (int frame = 1; frame <= 120; ++frame) {
        step(w);
        if (frame == 30) early = w.solids.back().velocity.dot(downhill);
        if (frame == 90) late = w.solids.back().velocity.dot(downhill);
    }
    moved = (w.solids.back().position - start).dot(downhill);
    return late - early; // м/с за 1 с
}

void incline() {
    const Real angle = Real(3.14159265358979323846) / 6, g = kGravity;
    Real moved = 0;
    const Real expected = g * (std::sin(angle) - Real(0.5) * std::cos(angle));
    const Real a = slide(angle, Real(0.5), moved);
    std::printf("брусок на наклоне 30°:\n");
    check("incline_slide_acceleration", "μ 0,5: ускорение вдоль склона, м/с²", a, expected * Real(0.97), expected * Real(1.03), "м/с²");
    slide(angle, Real(0.7), moved);
    check("incline_hold_mm", "μ 0,7: путь вниз за 2 с, мм", 1000 * moved, -1, 1, "мм");
}

void rest() {
    World w = world();
    floorOf(w);
    add(w, {Real(0.05), Real(0.05), Real(0.05)}, 1000, {0, Real(0.05), 0});
    const Outcome o = run(w, 60, 120, "rest");
    std::printf("куб 1 кг на полу, 2 с:\n");
    check("rest_overlap_mm", "перекрытие на второй секунде, мм", 1000 * o.deepest, 0, Real(0.5), "мм");
}

} // namespace
} // namespace kp::gpu

int main() {
    using namespace kp::gpu;
    const World w = world();
    std::printf("AVBD на CPU, double: итераций %d + послестабилизация, β %g 1/м, k₀ %g m/Δt²\n", w.iterations, double(w.settings.beta),
                double(w.settings.stiffnessStart));
    rest(), incline(), heavy(), column(10, 10, true), column(100, 10, false);
    std::printf("провалено проверок: %d\n", failures);
    return failures;
}
