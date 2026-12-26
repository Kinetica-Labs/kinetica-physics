#pragma once
// Симплекс GJK — до четырёх точек разности тел A − B — и ближайшая к началу координат точка на нём. Чем она ближе,
// тем ближе спуск к расстоянию между телами (Gjk.hpp).

#include "math/Vector3.hpp"

#include <algorithm>

namespace kp::gjk {

// Вершина симплекса: разность двух точек и сами эти точки тел A и B.
struct Vertex {
    Vector3 difference, onA, onB;
};

struct Simplex {
    Vertex vertex[4];
    Real weight[4] = {0, 0, 0, 0}; // барицентрические веса ближайшей к началу точки
    int count = 0;

    // Начинает спуск с одной вершины. Ответ — ближайшая к началу точка: она сама.
    Vector3 startFrom(const Vertex& first) {
        vertex[0] = first;
        weight[0] = 1;
        count = 1;
        return first.difference;
    }
    bool contains(Vector3 difference) const {
        for (int i = 0; i < count; ++i)
            if (difference == vertex[i].difference) return true;
        return false;
    }
    // Ближайшие точки тел A и B — с теми же весами, что и точка разности.
    Vector3 pointOnA() const {
        Vector3 point;
        for (int i = 0; i < count; ++i) point += weight[i] * vertex[i].onA;
        return point;
    }
    Vector3 pointOnB() const {
        Vector3 point;
        for (int i = 0; i < count; ++i) point += weight[i] * vertex[i].onB;
        return point;
    }
    // Ближайшая точка разности — по вершинам с положительным весом, тем, что останутся после reduce: до сжатия и
    // после него это одни и те же слагаемые в одном порядке.
    Vector3 closest() const {
        Vector3 point;
        for (int i = 0; i < count; ++i)
            if (weight[i] > 0) point += weight[i] * vertex[i].difference;
        return point;
    }
    // Оставляет только вершины с ненулевым весом: они несут ближайшую точку.
    void reduce() {
        int kept = 0;
        for (int i = 0; i < count; ++i)
            if (weight[i] > 0) {
                vertex[kept] = vertex[i];
                weight[kept] = weight[i];
                ++kept;
            }
        count = kept;
    }
};

// Ближайшая к началу координат точка отрезка ab — доля пути от a к b.
inline Real closestOnSegment(Vector3 a, Vector3 b) {
    const Vector3 ab = b - a;
    const Real share = -a.dot(ab) / ab.dot(ab);
    return share <= 0 ? 0 : share >= 1 ? 1 : share;
}

// Ближайшая к началу координат точка O треугольника abc — веса вершин a, b и c. Сначала проверяются вершины и рёбра:
// O ближе всего к вершине, если лежит за ней вдоль обоих её рёбер, и к ребру, если лежит снаружи от него. Ericson,
// «Real-Time Collision Detection», раздел 5.1.5.
inline Vector3 closestOnTriangle(Vector3 a, Vector3 b, Vector3 c) {
    const Vector3 ab = b - a;
    const Vector3 ac = c - a;

    // Как далеко O от вершины a вдоль рёбер ab и ac.
    const Real fromAalongAB = -ab.dot(a);
    const Real fromAalongAC = -ac.dot(a);
    if (fromAalongAB <= 0 && fromAalongAC <= 0) return {1, 0, 0};

    const Real fromBalongAB = -ab.dot(b);
    const Real fromBalongAC = -ac.dot(b);
    if (fromBalongAB >= 0 && fromBalongAC <= fromBalongAB) return {0, 1, 0};

    // Площади треугольников Oab, Oca и Obc в плоскости abc, со знаком: не больше нуля — O снаружи от этого ребра.
    const Real areaAB = fromAalongAB * fromBalongAC - fromBalongAB * fromAalongAC;
    if (areaAB <= 0 && fromAalongAB >= 0 && fromBalongAB <= 0) {
        const Real share = fromAalongAB / (fromAalongAB - fromBalongAB);
        return {1 - share, share, 0};
    }

    const Real fromCalongAB = -ab.dot(c);
    const Real fromCalongAC = -ac.dot(c);
    if (fromCalongAC >= 0 && fromCalongAB <= fromCalongAC) return {0, 0, 1};

    const Real areaCA = fromCalongAB * fromAalongAC - fromAalongAB * fromCalongAC;
    if (areaCA <= 0 && fromAalongAC >= 0 && fromCalongAC <= 0) {
        const Real share = fromAalongAC / (fromAalongAC - fromCalongAC);
        return {1 - share, 0, share};
    }

    const Real areaBC = fromBalongAB * fromCalongAC - fromCalongAB * fromBalongAC;
    const Real fromBalongBC = fromBalongAC - fromBalongAB;
    const Real beforeC = fromCalongAB - fromCalongAC;
    if (areaBC <= 0 && fromBalongBC >= 0 && beforeC >= 0) {
        const Real share = fromBalongBC / (fromBalongBC + beforeC);
        return {0, 1 - share, share};
    }

    // Внутри треугольника вес вершины — доля площади напротив неё.
    const Real area = areaBC + areaCA + areaAB;
    const Real weightB = areaCA / area;
    const Real weightC = areaAB / area;
    return {1 - weightB - weightC, weightB, weightC};
}

// Тетраэдр: начало координат снаружи той грани, от которой оно лежит по другую сторону, чем противоположная
// вершина. Среди таких граней берётся ближайшая точка (Ericson, раздел 5.1.6). Ложь — начало координат внутри.
//
// Когда тела обращены друг к другу почти параллельными гранями, тетраэдр плоский: внутренности у него нет, а
// сторону противоположной вершины решает округление. Такая грань проверяется всегда, иначе шум объявляет
// перекрытием зазор в сантиметр.
inline bool closestOnTetrahedron(const Vector3 (&corner)[4], Real (&weight)[4]) {
    // Вершины грани, за ними — противоположная вершина.
    constexpr int kFaces[4][4] = {{0, 1, 2, 3}, {0, 3, 1, 2}, {0, 2, 3, 1}, {1, 3, 2, 0}};
    constexpr Real kRoundoff = 64 * kEpsilon;

    Real extent = 0; // квадрат наибольшего расстояния вершины до начала координат
    for (const Vector3& point : corner) extent = std::max(extent, point.lengthSquare());

    Real least = -1; // квадрат расстояния до найденной точки; −1 — её ещё нет
    for (const auto& [i, j, k, opposite] : kFaces) {
        const Vector3 ab = corner[j] - corner[i];
        const Vector3 ac = corner[k] - corner[i];
        const Vector3 normal = ab.cross(ac);
        const Real originSide = -corner[i].dot(normal);
        const Real oppositeSide = (corner[opposite] - corner[i]).dot(normal);
        // Округление нормали — от рёбер, а не от неё самой: у грани-иглы она много короче их произведения.
        const bool isFlat = oppositeSide * oppositeSide <=
                            kRoundoff * kRoundoff * ab.lengthSquare() * ac.lengthSquare() * extent;
        if (!isFlat && originSide * oppositeSide > 0) continue;

        const Vector3 onFace = closestOnTriangle(corner[i], corner[j], corner[k]);
        Real candidate[4] = {0, 0, 0, 0};
        candidate[i] = onFace.x;
        candidate[j] = onFace.y;
        candidate[k] = onFace.z;
        Vector3 closest;
        for (int n = 0; n < 4; ++n) closest += candidate[n] * corner[n];

        const Real distanceSquare = closest.lengthSquare();
        if (least < 0 || distanceSquare < least) {
            least = distanceSquare;
            std::copy_n(candidate, 4, weight);
        }
    }
    return least >= 0;
}

// Обновляет веса симплекса так, чтобы они задавали ближайшую к началу координат точку. Ложь — начало координат внутри
// тетраэдра: формы перекрылись.
inline bool solve(Simplex& simplex) {
    const Vector3 corner[4] = {simplex.vertex[0].difference, simplex.vertex[1].difference, simplex.vertex[2].difference,
                               simplex.vertex[3].difference};
    if (simplex.count == 4) return closestOnTetrahedron(corner, simplex.weight);

    Vector3 weights{1, 0, 0};
    if (simplex.count == 2) {
        const Real share = closestOnSegment(corner[0], corner[1]);
        weights = {1 - share, share, 0};
    }
    if (simplex.count == 3) weights = closestOnTriangle(corner[0], corner[1], corner[2]);
    for (int i = 0; i < simplex.count; ++i) simplex.weight[i] = weights[i];
    return true;
}

// Добавляет в симплекс опорную точку next и передвигает closest — ближайшую к началу координат точку. Ложь —
// расстояние не убыло, симплекс прежний. overlap — начало координат внутри тетраэдра: ядра перекрылись.
inline bool grow(Simplex& simplex, const Vertex& next, Vector3& closest, bool& overlap) {
    if (simplex.contains(next.difference)) return false;

    // Вершины до сжатия (reduce) не меняются: чтобы вернуть прежний симплекс, хватит их числа и весов.
    const int count = simplex.count;
    Real weight[4];
    std::copy_n(simplex.weight, 4, weight);

    simplex.vertex[simplex.count++] = next;
    if (!solve(simplex)) return overlap = true;

    const Vector3 closer = simplex.closest();
    if (closer.lengthSquare() >= closest.lengthSquare()) {
        simplex.count = count;
        std::copy_n(weight, 4, simplex.weight);
        return false;
    }
    simplex.reduce();
    closest = closer;
    return true;
}

// Симплекс застрял: у кромки цилиндра опорные точки соседние, треугольник из них — игла, и округление портит его веса.
// Но closest — сама точка разности, и на отрезке от неё к next расстояние убывает. Спуск продолжается с этого отрезка.
inline bool restart(Simplex& simplex, const Vertex& next, Vector3& closest) {
    Simplex segment;
    segment.vertex[0] = {closest, simplex.pointOnA(), simplex.pointOnB()};
    segment.vertex[1] = next;
    segment.count = 2;
    solve(segment);

    const Vector3 closer = segment.closest();
    if (closer.lengthSquare() >= closest.lengthSquare()) return false;
    segment.reduce();
    simplex = segment;
    closest = closer;
    return true;
}

} // namespace kp::gjk
