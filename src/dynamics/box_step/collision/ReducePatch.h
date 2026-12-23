#pragma once
// Площадка касания — не больше четырёх точек, как b3ReduceManifoldPoints у Box3D (convex_manifold.c): первая —
// крайняя вдоль случайной касательной, вторая — дальняя от неё, третья и четвёртая — дающие наибольшую площадь.
// Четырёх точек хватает, чтобы тело стояло на грани, а широкий решатель берёт площадку целиком.

#include <collision/ContactPair.h>
#include <dynamics/box_step/Contact.h>
#include <math/StepMemory.h>

#include <algorithm>

namespace kp::boxstep {

struct PatchIndices {
    std::array<int, 4> ids{0, 1, 2, 3};
    int count;
};

namespace reduction {

constexpr float kFlat = 0.05f; // наклон (3°): зазор растёт от соседней точки круче — точка ещё в пути, а не держит
constexpr float kTie = 0.95f;  // приоритет первой из геометрически близких точек

struct Vertex {
    F3 at;
    float gap;
    int id;
    bool holds = true; // зазор — как у плоскости, наклонённой не круче kFlat: точка несёт груз уже сейчас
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

// Точка с наибольшей оценкой, если та больше minimum; ничья решается в пользу более ранней (kTie). Сначала — среди точек, которые держат:
// та, что ещё в пути, иначе вытеснит угол опоры, и тело на мелкой площадке падает.
template<bool includeTie = false, class Score> int extreme(const StepArray<Vertex>& points, float minimum, Score score)
{
    for (const bool holds : {true, false}) {
        int best = -1;
        float least = minimum;
        for (size_t i = 0; i < points.size(); ++i) {
            if (points[i].holds != holds) continue;
            const float value = score(points[i]);
            if (includeTie ? kTie * value >= least : kTie * value > least) least = value, best = int(i);
        }
        if (best >= 0) return best;
    }
    return -1;
}

// Отмечает точки, которые держат; ответ, м², — квадрат расстояния вдоль площадки, ближе которого две точки — одна.
inline float markHolding(StepArray<Vertex>& points, F3 n)
{
    const auto apart2 = [&](size_t i, size_t j) {
        const F3 d = points[i].at - points[j].at, planar = d - n.dot(d) * n;
        return planar.dot(planar);
    };
    float nearest = 0;
    for (size_t i = 0; i < points.size(); ++i)
        for (size_t j = 0; j < i; ++j) nearest = std::max(nearest, kFlat * kFlat * apart2(i, j));
    for (size_t i = 0; i < points.size(); ++i)
        for (size_t j = 0; j < i; ++j) {
            const float rise = points[i].gap - points[j].gap;
            if (rise * rise > kFlat * kFlat * std::max(nearest, apart2(i, j))) points[rise > 0 ? i : j].holds = false;
        }
    return nearest;
}

inline PatchIndices choose(StepArray<Vertex>& points, F3 n)
{
    PatchIndices chosen{{}, 0};
    const auto keep = [&](const Vertex& vertex) { chosen.ids[size_t(chosen.count++)] = vertex.id; };
    const float least = markHolding(points, n); // м²: ближе друг к другу точки — одна, меньше площадь — отрезок

    // Первая: крайняя вдоль касательной.
    const F3 direction = tangent(n);
    int best = extreme(points, -std::numeric_limits<float>::max(), [&](Vertex p) { return direction.dot(p.at) - p.gap; });
    if (best < 0) return chosen;
    const Vertex a = take(points, best);
    keep(a);

    // Вторая: дальняя от первой в плоскости касания; глубокое проникновение весит вдвое.
    best = extreme(points, least, [&](Vertex p) {
        const F3 d = p.at - a.at, planar = d - n.dot(d) * n;
        const float penetration = std::max(0.0f, -p.gap);
        return planar.dot(planar) + 4 * penetration * penetration;
    });
    if (best < 0) return chosen;
    const Vertex b = take(points, best);
    const F3 ab = b.at - a.at;
    keep(b);

    // Третья: наибольший треугольник с ребром ab, по любую сторону.
    const auto area = [&](F3 p) { return n.dot(ab.cross(p - a.at)); };
    best = extreme<true>(points, least, [&](Vertex p) { return float(kp::abs(area(p.at))); });
    if (best < 0) return chosen;
    const Vertex c = take(points, best);
    keep(c);

    // Четвёртая: дальше всех за одним из рёбер треугольника abc, с другой стороны от третьей.
    const float sign = area(c.at) < 0 ? -1.0f : 1.0f;
    best = extreme(points, least, [&](Vertex p) {
        return std::max({sign * n.dot((p.at - a.at).cross(ab)), sign * n.dot((p.at - b.at).cross(c.at - b.at)),
                         sign * n.dot((p.at - c.at).cross(a.at - c.at))});
    });
    if (best >= 0) keep(points[size_t(best)]);
    return chosen;
}

} // namespace reduction

// Прежние четыре точки, если все они есть среди count вершин с номерами idOf(i): пока грани и рёбра касания те же, выбор не меняется.
template<class IdOf> bool sameChoice(const Contact* before, int count, IdOf idOf, PatchIndices& chosen)
{
    if (!before || before->count != 4) return false;
    PatchIndices same{{}, 4};
    for (size_t k = 0; k < 4; ++k) {
        int i = 0;
        while (i < count && idOf(i) != before->features[k]) ++i;
        if (i == count) return false;
        same.ids[k] = i;
    }
    chosen = same;
    return true;
}

// Номера точек площадки пары, которые идут в решатель. Счёт — в осях опорной грани, чтобы выбор не зависел от мира.
inline PatchIndices vertices(const ContactPair& pair, const std::vector<Body>& bodies, const Contact* before)
{
    const ContactManifold& manifold = pair.manifold;
    PatchIndices chosen{{0, 1, 2, 3}, manifold.count};
    if (manifold.count <= 4 || sameChoice(before, manifold.count, [&](int i) { return manifold.points[size_t(i)].id; }, chosen)) return chosen;
    const Transform reference = manifold.faceOnB ? bodies[size_t(pair.b)].partPose(pair.partB) : bodies[size_t(pair.a)].partPose(pair.partA);
    const F3 normal = narrow(reference.localDirection(manifold.faceOnB ? -manifold.normal : manifold.normal));
    StepArray<reduction::Vertex> points;
    points.reserve(size_t(manifold.count));
    for (int i = 0; i < manifold.count; ++i) {
        const ContactPoint& point = manifold.points[size_t(i)];
        const Vector3 middle = 0.5 * (reference.localPoint(point.onA) + reference.localPoint(point.onB));
        points.push_back({narrow(middle), float(point.separation), i});
    }
    return reduction::choose(points, normal);
}

} // namespace kp::boxstep
