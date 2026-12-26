#pragma once
// Оставляет от площадки не больше четырёх точек (Contact хранит четыре; хватает, чтобы тело стояло на грани), как
// b3ReduceManifoldPoints у Box3D (convex_manifold.c). Точки берутся по очереди, и каждая растягивает площадку:
//   первая — крайняя вдоль постоянного косого направления в плоскости площадки;
//   вторая — самая далёкая от первой;
//   третья — даёт с ними самый большой треугольник;
//   четвёртая — выходит за этот треугольник дальше всех и добавляет к нему больше всего площади.
// Точки, которые ещё не держат тело, берутся в последнюю очередь (markSupporting).

#include "collision/narrowphase/Contact.hpp"
#include "collision/narrowphase/ContactMargin.hpp"
#include "memory/StepMemory.hpp"

#include <algorithm>
#include <limits>

namespace kp {

// Номера выбранных точек среди кандидатов: первые pointCount из indices.
struct PatchIndices {
    std::array<int, 4> indices{0, 1, 2, 3};
    int pointCount = 0;
};

namespace reduction {

// Уклон зазора вдоль площадки, около 3°: круче — точка ещё в пути и тело не держит.
constexpr float kFlatSlope = 0.05f;

// Оценка новой точки умножается на это число перед сравнением с лучшей, и из почти равных остаётся более ранняя
// (bias в b3ReduceManifoldPoints у Box3D). У положительных оценок новая должна быть лучше примерно на 5 %; у
// отрицательных (бывают у первой точки) множитель действует наоборот: слегка худшая поздняя точка вытеснит лучшую.
constexpr float kEarlierPointBias = 0.95f;

struct CandidatePoint {
    Float3 position;          // место точки в осях площадки, м
    float separation;         // зазор, м
    int index;                // номер среди тех, из кого выбирают
    bool isSupporting = true; // тело опирается на точку: зазор не растёт от других точек круче kFlatSlope
};

// Направление в плоскости площадки с нормалью n. Оно постоянное и косое: перпендикулярно ему не лежит ни одна
// сторона прямоугольной площадки, поэтому два угла не делят первое место.
inline Float3 tangent(Float3 n) {
    constexpr float kSkewA = 0.67f, kSkewB = -0.42f;
    if (n.x < -0.5f || n.x > 0.5f) return unit({kSkewA * n.y + kSkewB * n.z, -kSkewA * n.x, -kSkewB * n.x});
    if (n.y < -0.5f || n.y > 0.5f) return unit({kSkewA * n.y, -kSkewA * n.x + kSkewB * n.z, -kSkewB * n.y});
    return unit({kSkewA * n.z, kSkewB * n.z, -kSkewA * n.x - kSkewB * n.y});
}

// Квадрат длины вектора d вдоль площадки: его составляющая вдоль нормали n убрана.
inline float planarLengthSquared(Float3 d, Float3 n) {
    const Float3 planar = d - n.dot(d) * n;
    return planar.dot(planar);
}

// Забирает точку из кандидатов: на её место встаёт последняя.
inline CandidatePoint extractPoint(StepArray<CandidatePoint>& points, int i) {
    const CandidatePoint taken = points[i];
    points[i] = points.back();
    points.pop_back();
    return taken;
}

// Номер точки с наибольшей оценкой score или −1, если ни одна не проходит. Оценка с множителем kEarlierPointBias
// должна превысить minimum (при acceptsEqual — не быть меньше) и лучшую из прежних, поэтому при почти равных
// побеждает более ранняя. Сначала идут точки, на которые тело опирается: точка, ещё идущая к опоре, вытеснила бы
// угол опоры, и тело на мелкой площадке упало бы.
template<bool acceptsEqual = false, class Score>
int findBestIndex(const StepArray<CandidatePoint>& points, float minimum, Score score) {
    for (const bool isSupporting : {true, false}) {
        int best = -1;
        float bestValue = minimum;
        for (size_t i = 0; i < points.size(); ++i) {
            if (points[i].isSupporting != isSupporting) continue;
            const float value = score(points[i]);
            if (acceptsEqual ? kEarlierPointBias * value >= bestValue : kEarlierPointBias * value > bestValue) {
                bestValue = value;
                best = int(i);
            }
        }
        if (best >= 0) return best;
    }
    return -1;
}

// Отмечает точки, на которые тело ещё не опирается: зазор больше, чем у другой точки, быстрее чем на kFlatSlope на
// метр вдоль площадки — точка выше и придёт к опоре позже, потому что тело наклонено. Расстояние между точками
// берётся не меньше kFlatSlope × поперечник площадки. Возвращает квадрат этого расстояния, м²: ближе — одна точка.
inline float markSupporting(StepArray<CandidatePoint>& points, Float3 n) {
    const auto distanceSquared = [&](size_t i, size_t j) {
        return planarLengthSquared(points[i].position - points[j].position, n);
    };

    float mergeDistanceSquared = 0;
    for (size_t i = 0; i < points.size(); ++i)
        for (size_t j = 0; j < i; ++j)
            mergeDistanceSquared = std::max(mergeDistanceSquared, kFlatSlope * kFlatSlope * distanceSquared(i, j));

    for (size_t i = 0; i < points.size(); ++i)
        for (size_t j = 0; j < i; ++j) {
            const float rise = points[i].separation - points[j].separation;
            if (rise * rise > kFlatSlope * kFlatSlope * std::max(mergeDistanceSquared, distanceSquared(i, j)))
                points[rise > 0 ? i : j].isSupporting = false;
        }
    return mergeDistanceSquared;
}

// Насколько p выходит за треугольник abc, м²: за тем ребром, за которым дальше всего. Мера — удвоенная площадь
// треугольника, который p образует с этим ребром; меньше нуля — p внутри. sign — обход abc вокруг нормали n.
inline float outsideTriangle(Float3 p, Float3 a, Float3 b, Float3 c, Float3 n, float sign) {
    return std::max(
        {sign * n.dot((p - a).cross(b - a)), sign * n.dot((p - b).cross(c - b)), sign * n.dot((p - c).cross(a - c))});
}

// Выбирает до четырёх точек площадки с нормалью n. Массив points при этом изменяется.
inline PatchIndices choose(StepArray<CandidatePoint>& points, Float3 n) {
    PatchIndices chosen{{}, 0};
    const auto keep = [&](const CandidatePoint& point) { chosen.indices[chosen.pointCount++] = point.index; };
    const float minSpread = markSupporting(points, n);

    // Первая: крайняя вдоль косого направления; проникновение в оценке прибавляется.
    const Float3 direction = tangent(n);
    int best = findBestIndex(points, -std::numeric_limits<float>::max(),
                             [&](CandidatePoint p) { return direction.dot(p.position) - p.separation; });
    if (best < 0) return chosen;
    const CandidatePoint first = extractPoint(points, best);
    keep(first);

    // Вторая: дальняя от первой вдоль площадки; глубокое проникновение весит вдвое.
    best = findBestIndex(points, minSpread, [&](CandidatePoint p) {
        const float penetration = std::max(0.0f, -p.separation);
        return planarLengthSquared(p.position - first.position, n) + 4 * penetration * penetration;
    });
    if (best < 0) return chosen;
    const CandidatePoint second = extractPoint(points, best);
    const Float3 firstToSecond = second.position - first.position;
    keep(second);

    // Третья: наибольший треугольник на отрезке между первыми двумя, по любую его сторону.
    const auto twiceArea = [&](Float3 p) { return n.dot(firstToSecond.cross(p - first.position)); };
    best = findBestIndex<true>(points, minSpread,
                               [&](CandidatePoint p) { return float(kp::abs(twiceArea(p.position))); });
    if (best < 0) return chosen;
    const CandidatePoint third = extractPoint(points, best);
    keep(third);

    // Четвёртая: дальше всех за каким-нибудь ребром треугольника. Если все точки внутри него, четвёртой нет.
    const float sign = twiceArea(third.position) < 0 ? -1.0f : 1.0f;
    best = findBestIndex(points, minSpread, [&](CandidatePoint p) {
        return outsideTriangle(p.position, first.position, second.position, third.position, n, sign);
    });
    if (best >= 0) keep(points[best]);
    return chosen;
}

} // namespace reduction

// Если среди count вершин ещё есть все четыре точки прошлого кадра, берёт их же: пока касание идёт теми же гранями и
// рёбрами, выбор не прыгает от кадра к кадру. Вершина i — это номер черты idOf(i) и зазор gapOf(i), м.
//
// Прежние точки не годятся, если какая-то из оставленных вершин ушла глубже их всех больше чем на kContactDistance.
// Повернувшийся куб давит новым углом, а у прежних зазор ещё есть: решатель не узнал бы об ударе, и кубы вошли бы друг
// в друга, пока одна из прежних точек не пропала бы сама.
template<class IdOf, class GapOf>
bool reusePreviousChoice(const Contact* previous, int count, IdOf idOf, GapOf gapOf, PatchIndices& chosen) {
    if (!previous || previous->pointCount != 4) return false;
    PatchIndices reused{{}, 4};
    Real lowestReused = std::numeric_limits<Real>::infinity();
    for (size_t k = 0; k < 4; ++k) {
        int i = 0;
        while (i < count && idOf(i) != previous->featureIds[k]) ++i;
        if (i == count) return false;
        reused.indices[k] = i;
        lowestReused = std::min(lowestReused, Real(gapOf(i)));
    }
    for (int i = 0; i < count; ++i)
        if (gapOf(i) < lowestReused - kContactDistance) return false;
    chosen = reused;
    return true;
}

} // namespace kp
