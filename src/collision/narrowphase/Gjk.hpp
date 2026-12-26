#pragma once
// Расстояние между двумя выпуклыми телами: алгоритм GJK (Gilbert, Johnson, Keerthi, 1988). Симплекс в разности тел A
// − B шаг за шагом сдвигается к началу координат, пока не станет ближайшим.

#include "collision/narrowphase/GjkSimplex.hpp"
#include "collision/shapes/Support.hpp"
#include "math/Transform.hpp"

#include <algorithm>
#include <limits>

namespace kp {

// Ближайшие точки двух форм (closestPoints, closestPointsOf).
struct ClosestPoints {
    // Расстояние между поверхностями форм, с учётом радиусов. Отрицательное — скруглённые оболочки перекрылись. У
    // двух точечных ядер глубина известна и при совпадении центров.
    Real distance = 0;
    Vector3 onA, onB; // ближайшие точки поверхностей, мир
    Vector3 normal;   // единичная, от A к B
    // Неразрешённое касание или перекрытие ядер. Для двух точечных ядер глубина известна и флаг остаётся false даже
    // при совпадении центров (нормаль тогда не единственна). При true расстояние и нормаль не определены, для
    // многогранников дальше работает теорема о разделяющей оси (Sat.hpp). У пары с цилиндром так бывает только при
    // перекрытии глубже самого цилиндра: его ядро ужимается, пока глубина не найдётся (closestPointsOf).
    bool coresOverlap = false;
    int iterations = 0;
    // Формы дальше запрошенного предела (closestPoints, farther): это доказано, точки и нормаль не досчитаны, а
    // distance — нижняя граница расстояния между поверхностями (опорная плоскость последнего шага спуска), не меньше
    // farther.
    bool beyond = false;
    // При beyond — нормаль той опорной плоскости в осях A, не единичная: по ней граница
    // пересчитывается при других позах (одна пара опорных точек вместо спуска). Без beyond — ноль.
    Vector3 axis;
};

// Симплекс прошлого кадра номерами опорных точек обеих форм. За кадр тела сдвигаются мало, и ближайшие точки обычно
// лежат на тех же чертах: спуск с него кончается за один-два шага вместо десятка (Box3D, b3SimplexCache). Ответ от
// него не зависит: любые точки форм — законное начало спуска.
struct SimplexCache {
    static constexpr SupportId kNone = 0xffff;
    SupportId a[3] = {kNone, kNone, kNone}, b[3] = {kNone, kNone, kNone};
};

// Форма и её место. Вершины нужны только многограннику.
struct PlacedShape {
    const ShapeData& shape;
    const Vector3* vertices;
    const Transform& pose;

    // Самая далёкая вдоль direction точка ядра, в осях формы.
    Vector3 support(Vector3 direction) const { return supportOf(shape, vertices, direction); }
    Vector3 supportById(SupportId id) const { return supportAt(shape, vertices, id); }
    bool isPoint() const { return hasPointCore(shape, vertices); }
};

namespace gjk {

// Запас, с которым нижняя граница расстояния обязана превысить предел: ошибка округления расстояния GJK — порядка
// 1e-13 м, поэтому пара, отвергнутая по границе, отвергается и полным счётом.
constexpr Real kBeyondMargin = Real(1e-9);

// Предел шагов спуска. У кромки цилиндра в десятке микрон от другого тела их нужно до сотни; при 64 нормаль не
// досчитывалась.
constexpr int kDescentLimit = 128;

// Спуск GJK: симплекс и closest — ближайшая к началу координат точка разности ядер. Ложь — ядра перекрылись.
//
// apart — расстояние между ядрами, дальше которого точный ответ не нужен. Вся разность ядер лежит за плоскостью через
// опорную точку next с нормалью closest, то есть не ближе closest · next / |closest| к началу координат. Эта граница
// больше apart — спуск кончается: result.beyond, и в result.distance сама граница (van den Bergen, «Collision Detection
// in Interactive 3D Environments», 2003, раздел 4.3.4).
//
// enough — продвижение, меньше которого спуск кончается, доля квадрата расстояния: на гладкой кромке цилиндра он сходится
// постепенно, и последние знаки стоят половины шагов.
template<class Support> bool descend(Support&& support, Simplex& simplex, Vector3& closest, ClosestPoints& result,
                                     Real apart, Real enough = 64 * kEpsilon) {
    // Квадрат размера самой разности: относительно него closest считается нулём.
    Real scale = closest.lengthSquare();
    for (int i = 0; i < simplex.count; ++i) scale = std::max(scale, simplex.vertex[i].difference.lengthSquare());

    for (result.iterations = 1; result.iterations <= kDescentLimit; ++result.iterations) {
        const Real distanceSquare = closest.lengthSquare();
        if (distanceSquare <= kEpsilon * kEpsilon * scale) return false;

        const Vertex next = support(-closest);
        const Real along = closest.dot(next.difference);
        if (along > 0 && along * along > apart * apart * distanceSquare) {
            result.axis = closest;
            result.distance = along / closest.length();
            result.beyond = true;
            return true;
        }
        scale = std::max(scale, next.difference.lengthSquare());

        // Насколько новая опорная точка ближе к началу координат. Продвижения нет — ответ найден.
        const Real advance = distanceSquare - along;
        if (advance <= enough * distanceSquare) break;

        bool overlap = false;
        if (grow(simplex, next, closest, overlap)) {
            if (overlap) return false;
            continue;
        }
        // Расстояние не убыло. Продвижение мельче округления — ответ найден; иначе врёт симплекс, а не граница.
        if (advance <= 64 * kEpsilon * sqrt(distanceSquare * scale) || !restart(simplex, next, closest)) break;
    }
    return true;
}

// Для точечных ядер d = |cB − cA| − rA − rB, включая совпадающие центры.
inline ClosestPoints pointCoreGap(const PlacedShape& a, const PlacedShape& b, Real farther) {
    const Vector3 centreA = a.pose.position;
    const Vector3 centreB = b.pose.position;
    const Real radiusA = a.shape.radius;
    const Real radiusB = b.shape.radius;
    Vector3 delta = centreB - centreA;
    Real factor = 1;
    if (!isFinite(delta.x) || !isFinite(delta.y) || !isFinite(delta.z)) {
        delta = Real(0.5) * centreB - Real(0.5) * centreA;
        factor = 2;
    }
    const Real scale = std::max({abs(delta.x), abs(delta.y), abs(delta.z)});
    ClosestPoints result;
    if (scale == 0) {
        // Любая единичная нормаль допустима. При разных радиусах обмен тел меняет знак.
        result.normal = {0, radiusA >= radiusB ? Real(1) : Real(-1), 0};
        result.distance = -radiusA - radiusB;
    } else {
        // Нормируем до возведения в квадрат, даже если scale — субнормальное число.
        const Vector3 scaled{delta.x / scale, delta.y / scale, delta.z / scale};
        const Real length = scaled.length();
        result.normal = (1 / length) * scaled;
        const Real span = factor * length;
        result.distance = scale <= std::numeric_limits<Real>::max() / span
                              ? (scale * span - radiusA) - radiusB
                              : scale * ((span - radiusA / scale) - radiusB / scale);
    }
    result.beyond = result.distance > farther + kBeyondMargin;
    result.onA = centreA + radiusA * result.normal;
    result.onB = centreB - radiusB * result.normal;
    return result;
}

// Номер точки p формы — той, что вернул supportOf.
inline SupportId supportId(const PlacedShape& placed, Vector3 p) {
    const ShapeData& shape = placed.shape;
    switch (shape.kind) {
    case ShapeKind::Segment: return p.y < 0 ? 0 : 1;
    case ShapeKind::Cylinder: return rimId(p);
    case ShapeKind::Hull: {
        const Vector3* first = placed.vertices + shape.firstVertex;
        const auto isNearer = [&](Vector3 u, Vector3 v) { return (u - p).lengthSquare() < (v - p).lengthSquare(); };
        return SupportId(std::min_element(first, first + shape.vertexCount, isNearer) - first);
    }
    default: return 0;
    }
}

inline void remember(SimplexCache& cache, const Simplex& simplex, const PlacedShape& a, const PlacedShape& b,
                     const Transform& toB) {
    cache = {};
    for (int i = 0; i < std::min(simplex.count, 3); ++i) {
        cache.a[i] = supportId(a, simplex.vertex[i].onA);
        cache.b[i] = supportId(b, toB.localPoint(simplex.vertex[i].onB));
    }
}

// Симплекс из памяти в нынешних позах и ближайшая к началу координат точка closest; ложь — память пуста или симплекс выродился.
inline bool recall(const SimplexCache& cache, Simplex& simplex, Vector3& closest, const PlacedShape& a,
                   const PlacedShape& b, const Transform& toB) {
    for (simplex.count = 0; simplex.count < 3 && cache.a[simplex.count] != SimplexCache::kNone; ++simplex.count) {
        const Vector3 onA = a.supportById(cache.a[simplex.count]);
        const Vector3 onB = toB.point(b.supportById(cache.b[simplex.count]));
        simplex.vertex[simplex.count] = {onA - onB, onA, onB};
    }
    if (simplex.count == 0) return false;

    solve(simplex);
    closest = simplex.closest();
    simplex.reduce();
    return simplex.count > 0 && isFinite(closest.x) && isFinite(closest.y) && isFinite(closest.z);
}

// Ответ по законченному спуску: closest — ближайшая точка разности ядер в осях A. Поверхности отстоят от ядер на радиусы.
inline void placeOnSurfaces(ClosestPoints& result, const Simplex& simplex, Vector3 closest, const Transform& poseA,
                            Real radiusA, Real radiusB) {
    const Real coreDistance = closest.length();
    if (coreDistance == 0) {
        result.coresOverlap = true;
        return;
    }

    const Vector3 normal = (-1 / coreDistance) * closest; // closest направлен от B к A
    result.normal = poseA.direction(normal);
    result.onA = poseA.point(simplex.pointOnA() + radiusA * normal);
    result.onB = poseA.point(simplex.pointOnB() + -radiusB * normal);
    result.distance = coreDistance - radiusA - radiusB;
}

// Расстояние между ядрами как они есть; farther — предел расстояния между поверхностями (closestPoints).
inline ClosestPoints betweenCores(const PlacedShape& a, const PlacedShape& b, Real farther, SimplexCache* cache) {
    // Вся работа идёт в осях тела A: там числа порядка размеров тел, а не их удалённости от начала координат. В мир
    // переводится только ответ.
    const Transform toB = a.pose.relative(b.pose);

    // Опорная точка разности в направлении d: самая далёкая точка A вдоль d минус самая далёкая точка B вдоль −d.
    const auto support = [&](Vector3 d) {
        const Vector3 onA = a.support(d);
        const Vector3 onB = toB.point(b.support(toB.localDirection(-d)));
        return Vertex{onA - onB, onA, onB};
    };

    Simplex simplex;
    Vector3 closest;
    if (!cache || !recall(*cache, simplex, closest, a, b, toB)) {
        simplex.vertex[0] = support(toB.position);
        simplex.weight[0] = 1;
        simplex.count = 1;
        closest = simplex.vertex[0].difference;
    }

    const Real squared = closest.lengthSquare();
    const bool isMeasurable = squared >= std::numeric_limits<Real>::min() && isFinite(squared);
    if (!isMeasurable && a.isPoint() && b.isPoint()) return pointCoreGap(a, b, farther);

    ClosestPoints result;
    if (!descend(support, simplex, closest, result, farther + a.shape.radius + b.shape.radius + kBeyondMargin)) {
        result.coresOverlap = true;
        return result;
    }
    if (cache) remember(*cache, simplex, a, b, toB);
    if (result.beyond) result.distance -= a.shape.radius + b.shape.radius;
    else placeOnSurfaces(result, simplex, closest, a.pose, a.shape.radius, b.shape.radius);
    return result;
}

constexpr Real kCoreShrink = Real(1e-6); // м: первое ужатие, допуск перекрытия

// Ужать ядро цилиндра можно не больше чем до девяти десятых его меньшего размера; прочие формы не ужимаются.
inline Real mostShrink(const ShapeData& shape) {
    return shape.kind == ShapeKind::Cylinder ? Real(0.9) * std::min(shape.halfLength, shape.coreRadius) : Real(0);
}
inline ShapeData shrunk(const ShapeData& shape, Real by) {
    if (shape.kind != ShapeKind::Cylinder) return shape;
    return cylinderData(shape.halfLength + shape.radius, shape.coreRadius + shape.radius, shape.radius + by);
}

// Ответ для ужатых форм — на настоящих: у кромки ужатая форма отстоит от настоящей, и её зазор бывал положительным
// при перекрытии в миллиметр. Зазор вдоль n между опорными плоскостями настоящих форм не больше расстояния между
// ними.
inline void measureOnSurfaces(ClosestPoints& result, const PlacedShape& a, const PlacedShape& b) {
    const Vector3 n = result.normal;
    // Насколько настоящая форма выступает вдоль direction за найденную точку.
    const auto outward = [](const PlacedShape& placed, Vector3 direction, Vector3 found) {
        const Vector3 farthest = placed.pose.point(placed.support(placed.pose.localDirection(direction)));
        return direction.dot(farthest - found) + placed.shape.radius;
    };
    result.onA += outward(a, n, result.onA) * n;
    result.onB -= outward(b, -1 * n, result.onB) * n;
    result.distance = n.dot(result.onB - result.onA);
}

} // namespace gjk

// У цилиндра ядро — он сам или почти он сам, поэтому его ядро перекрывается с другим телом при первом же касании, и
// глубина пропадает именно тогда, когда она нужна: острый цилиндр, лежащий на грани, «перекрыт» всегда. Глубину
// возвращает то же ядро, ужатое на shrink: ужатый цилиндр со скруглением на shrink больше — та же форма, кроме
// кромки, которая скруглена сильнее. Пока перекрытие мельче shrink, ужатые ядра разделены и нормаль между ними
// известна; глубина вдоль неё меряется уже на настоящих формах (measureOnSurfaces). Если мало — ужатие растёт.
inline ClosestPoints closestPointsOf(const PlacedShape& a, const PlacedShape& b, Real farther, SimplexCache* cache) {
    ClosestPoints result = gjk::betweenCores(a, b, farther, cache);
    const bool hasCylinder = a.shape.kind == ShapeKind::Cylinder || b.shape.kind == ShapeKind::Cylinder;
    if (!result.coresOverlap || !hasCylinder) return result;

    const Real limitA = gjk::mostShrink(a.shape);
    const Real limitB = gjk::mostShrink(b.shape);
    for (Real shrink = gjk::kCoreShrink;; shrink *= 8) {
        const ShapeData smallerA = gjk::shrunk(a.shape, std::min(shrink, limitA));
        const ShapeData smallerB = gjk::shrunk(b.shape, std::min(shrink, limitB));
        const int spent = result.iterations;
        // Без предела: ужатая форма дальше настоящей, и «дальше предела» о ней ничего не доказывает.
        result = gjk::betweenCores({smallerA, a.vertices, a.pose}, {smallerB, b.vertices, b.pose},
                                   std::numeric_limits<Real>::infinity(), cache);
        result.iterations += spent;

        if (!result.coresOverlap) {
            gjk::measureOnSurfaces(result, a, b);
            return result;
        }
        if (shrink >= limitA && shrink >= limitB) return result;
    }
}

} // namespace kp
