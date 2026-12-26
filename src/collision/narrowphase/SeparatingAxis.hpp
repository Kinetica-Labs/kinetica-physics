#pragma once
// Разделяющая ось двух выпуклых многогранников: из чего складывается её поиск. Сам поиск — в Sat.hpp, быстрый, по восемь
// чисел за команду, — в WideHullAxes.hpp.

#include "collision/shapes/HullView.hpp"
#include "math/Transform.hpp"

#include <algorithm>
#include <optional>

namespace kp {

// Многогранник в общих осях пары: вершины и нормали граней уже повёрнуты.
struct TransformedView {
    HullView shape;
    const Vector3* vertices = nullptr;
    const Vector3* normals = nullptr;
    Vector3 centre;

    // Самая далёкая вершина вдоль direction; при равенстве — с меньшим номером.
    Vector3 support(Vector3 direction) const {
        int best = 0;
        Real most = vertices[0].dot(direction);
        for (int i = 1; i < shape.vertexCount; ++i)
            if (const Real along = vertices[i].dot(direction); along > most) {
                most = along;
                best = i;
            }
        return vertices[best];
    }
    // Любая точка грани: её первая вершина.
    Vector3 pointOnFace(int face) const { return vertices[shape.loops[shape.faces[face].first]]; }
};

// Вершины и нормали hull в позе pose — в массивы вызывающего (не меньше vertexCount и faceCount).
inline TransformedView transformedView(const HullView& hull, const Transform& pose, Vector3* vertices,
                                       Vector3* normals) {
    for (int i = 0; i < hull.vertexCount; ++i) vertices[i] = pose.point(hull.vertices[i]);
    for (int f = 0; f < hull.faceCount; ++f) normals[f] = pose.direction(hull.faces[f].normal);
    return {hull, vertices, normals, pose.position};
}

// Многогранник в своих осях, без поворотов: вершины — его же массив, нормали граней —
// копия в normals (не меньше faceCount). Числа те же, что у transformedView в позе
// Transform{}, кроме знака нулевой координаты — ответ тот же бит в бит.
inline TransformedView localView(const HullView& hull, Vector3* normals) {
    for (int f = 0; f < hull.faceCount; ++f) normals[f] = hull.faces[f].normal;
    return {hull, hull.vertices, normals, Vector3{}};
}

// Ось грани тела B или пары рёбер принимается, только если она лучше оси грани тела A больше чем на этот запас. У
// параллельных граней оси равны с точностью до округления, и без запаса выбор прыгал бы от шага к шагу.
constexpr Real kFacePreference = Real(1e-9); // м

struct SeparatingAxis {
    enum class Kind { FaceA, FaceB, EdgePair };
    Kind kind = Kind::FaceA;
    // Положительное — зазор вдоль оси: тела разделены, но это не расстояние между ними (его даёт ClosestPoints.hpp).
    // Отрицательное — глубина перекрытия.
    Real separation = 0;
    Vector3 normal;   // единичная, от A к B
    int featureA = 0; // грань A; для пары рёбер — ребро A
    int featureB = 0; // грань B; для пары рёбер — ребро B
};

namespace sat {

// Зазор вдоль нормали грани: от её плоскости до самой глубокой вершины другого тела.
struct FaceChoice {
    int face;
    Real gap;
    Real maximum; // наибольший зазор среди граней; ответ отстаёт от него не больше чем на округление
};

// Грань тела of с наибольшим зазором. Зазоры, которые отличаются меньше чем на tie, равны: из таких граней берётся
// первая наружная.
FaceChoice faceAxis(const TransformedView& of, const TransformedView& other, Real tie);

// Ось пары рёбер: edgeA тела A и edgeB тела B. Пусто, если она ничего не решает: рёбра не образуют грань разности
// Минковского или почти параллельны, и тогда ось не лучше нормали какой-нибудь грани.
std::optional<SeparatingAxis> edgePairAxis(const TransformedView& A, const TransformedView& B, int edgeA, int edgeB);

// Ось наружной грани (ConvexHull::outerFace), если она есть у одного из тел.
std::optional<SeparatingAxis> outerFaceAxis(const TransformedView& A, const TransformedView& B);

// Радиус шара с центром в начале осей формы внутри неё; не больше нуля — начало осей снаружи.
Real innerRadius(const HullView& hull);

// С какой точностью известен зазор вдоль оси.
inline Real axisRoundoff(const TransformedView& a, const TransformedView& b) {
    return 64 * kEpsilon * (a.shape.boundingRadius + b.shape.boundingRadius + (a.centre - b.centre).length());
}

// Ребру на единичной сфере соответствует дуга между нормалями его граней. Достигает ли проекция точки на нормаль
// значения bound где-нибудь на этой дуге? На концах дуги проекции равны atStart и atEnd, cosine — косинус её угла.
//
// Наибольшая проекция — на конце дуги или внутри неё; внутри — только если beyondEnd ≥ 0, и тогда её квадрат равен
// (larger² sineSquared + beyondEnd²) / sineSquared. У почти совпавших нормалей ответ — «да».
//
// Условия сложены побитово, без переходов: у крупных оболочек отсев проходит одно ребро из шести, и переход
// предсказывался бы наугад. Box3D, b3TestEdgeCandidateSorted (src/convex_manifold_wide.inl, MIT; Cairn Overturf, Dirk
// Gregorius).
inline bool arcReaches(Real atStart, Real atEnd, Real cosine, Real bound) {
    constexpr Real kSameNormals = Real(1e-4); // квадрат синуса: при меньшем нормали почти совпали
    const Real larger = std::max(atStart, atEnd);
    const Real smaller = std::min(atStart, atEnd);
    const Real beyondEnd = smaller - cosine * larger;
    const Real sineSquared = 1 - cosine * cosine;
    const bool insideReaches = beyondEnd * beyondEnd >= (bound - larger) * (bound + larger) * sineSquared;
    return (larger >= bound) | ((beyondEnd >= 0) & ((sineSquared < kSameNormals) | insideReaches));
}

} // namespace sat
} // namespace kp
