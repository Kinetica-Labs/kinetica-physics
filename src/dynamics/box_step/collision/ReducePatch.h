#pragma once
// Площадка касания — не больше четырёх точек, как b3ReduceManifoldPoints у Box3D (convex_manifold.c): первая —
// крайняя вдоль случайной касательной, вторая — дальняя от неё, третья и четвёртая — дающие наибольшую площадь.
// Четырёх точек хватает, чтобы тело стояло на грани, а широкий решатель берёт площадку целиком.

#include "../lanes/Lanes.h"
#include <dynamics/box_step/BoxStep.h>
#include <math/StepMemory.h>

#include <algorithm>

namespace kp::boxstep {

struct PatchIndices {
    std::array<int, 4> ids{0, 1, 2, 3};
    int count;
};

namespace reduction {

constexpr float kBand = 0.02f; // м, полоса активной площадки
constexpr float kTie = 0.95f;  // приоритет первой из геометрически близких точек

struct Vertex {
    F3 at;
    float gap;
    int id;
};

// Касательная к нормали n: постоянный косой вектор, чтобы первая точка не зависела от осей тела.
inline F3 tangent(F3 n)
{
    constexpr float a = 0.67f, b = -0.42f;
    if (n.x < -0.5f || n.x > 0.5f) return unit({a * n.y + b * n.z, -a * n.x, -b * n.x});
    if (n.y < -0.5f || n.y > 0.5f) return unit({a * n.y, -a * n.x + b * n.z, -b * n.y});
    return unit({a * n.z, b * n.z, -a * n.x - b * n.y});
}

inline Vertex take(StepArray<Vertex>& points, int i)
{
    const Vertex taken = points[size_t(i)];
    points[size_t(i)] = points.back();
    points.pop_back();
    return taken;
}

// Точка с наибольшей оценкой, если та больше minimum; ничья решается в пользу более ранней (kTie).
template<bool includeTie = false, class Score> int extreme(const StepArray<Vertex>& points, float minimum, Score score)
{
    int best = -1;
    for (size_t i = 0; i < points.size(); ++i) {
        const float value = score(points[i]);
        if (includeTie ? kTie * value >= minimum : kTie * value > minimum) minimum = value, best = int(i);
    }
    return best;
}

inline PatchIndices choose(StepArray<Vertex>& points, F3 n)
{
    PatchIndices chosen{{}, 0};
    const auto keep = [&](const Vertex& vertex) { chosen.ids[size_t(chosen.count++)] = vertex.id; };

    // Первая: крайняя вдоль касательной среди точек в полосе касания.
    const F3 direction = tangent(n);
    int best = extreme(points, -std::numeric_limits<float>::max(), [&](Vertex p) {
        return p.gap <= kBand ? direction.dot(p.at) - p.gap : -std::numeric_limits<float>::infinity();
    });
    if (best < 0) return chosen;
    const Vertex a = take(points, best);
    keep(a);

    // Вторая: дальняя от первой в плоскости касания; глубокое проникновение весит вдвое.
    best = extreme(points, 0, [&](Vertex p) {
        const F3 d = p.at - a.at, planar = d - n.dot(d) * n;
        const float penetration = std::max(0.0f, -p.gap);
        return planar.dot(planar) + 4 * penetration * penetration;
    });
    if (best < 0) return chosen;
    const Vertex b = take(points, best);
    const F3 ab = b.at - a.at, planar = ab - n.dot(ab) * n;
    const float depth = std::max(0.0f, -b.gap);
    if (planar.dot(planar) + 4 * depth * depth < kBand * kBand) return chosen;
    keep(b);

    // Третья: наибольший треугольник с ребром ab, по любую сторону.
    const auto area = [&](F3 p) { return n.dot(ab.cross(p - a.at)); };
    best = extreme<true>(points, kBand * kBand, [&](Vertex p) { return float(kp::abs(area(p.at))); });
    if (best < 0) return chosen;
    const Vertex c = take(points, best);
    keep(c);

    // Четвёртая: дальше всех за одним из рёбер треугольника abc, с другой стороны от третьей.
    const float sign = area(c.at) < 0 ? -1.0f : 1.0f;
    best = extreme(points, kBand * kBand, [&](Vertex p) {
        return std::max({sign * n.dot((p.at - a.at).cross(ab)), sign * n.dot((p.at - b.at).cross(c.at - b.at)),
                         sign * n.dot((p.at - c.at).cross(a.at - c.at))});
    });
    if (best >= 0) keep(points[size_t(best)]);
    return chosen;
}

} // namespace reduction

// Номера точек площадки пары, которые идут в решатель. Счёт — в осях опорной грани, чтобы выбор не зависел от мира.
inline PatchIndices vertices(const ContactPair& pair, const std::vector<Body>& bodies)
{
    const ContactManifold& manifold = pair.manifold;
    if (manifold.count <= 4) return {{0, 1, 2, 3}, manifold.count};
    const Transform reference =
        manifold.faceOnB ? bodies[pair.b].part(pair.partB).pose() : bodies[pair.a].part(pair.partA).pose();
    const F3 normal = narrow(reference.localDirection(manifold.faceOnB ? -manifold.normal : manifold.normal));
    StepArray<reduction::Vertex> points;
    points.reserve(size_t(manifold.count));
    for (int i = 0; i < manifold.count; ++i) {
        const ContactPoint& point = manifold.points[i];
        const Vector3 middle = 0.5 * (reference.localPoint(point.onA) + reference.localPoint(point.onB));
        points.push_back({narrow(middle), float(point.separation), i});
    }
    return reduction::choose(points, normal);
}

} // namespace kp::boxstep
