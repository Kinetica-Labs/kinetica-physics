#pragma once
// Симплекс GJK — до четырёх точек разности тел A − B — и ближайшая к началу координат точка на нём. Чем она ближе,
// тем ближе спуск к расстоянию между телами (Gjk.hpp).

#include "math/Vector3.hpp"

#include <algorithm>

namespace kp::gjk {

// Вершина симплекса: точка разности w = a − b и породившие её точки тел.
struct Vertex {
    Vector3 w, a, b;
};

struct Simplex {
    Vertex vertex[4];
    Real weight[4] = {0, 0, 0, 0}; // барицентрические веса ближайшей к началу точки
    int count = 0;

    bool contains(Vector3 w) const {
        for (int i = 0; i < count; ++i)
            if (w.x == vertex[i].w.x && w.y == vertex[i].w.y && w.z == vertex[i].w.z) return true;
        return false;
    }
    // Ближайшие точки тел A и B — с теми же весами, что и точка разности.
    Vector3 pointOnA() const {
        Vector3 point;
        for (int i = 0; i < count; ++i) point += weight[i] * vertex[i].a;
        return point;
    }
    Vector3 pointOnB() const {
        Vector3 point;
        for (int i = 0; i < count; ++i) point += weight[i] * vertex[i].b;
        return point;
    }
    // Ближайшая точка разности — по вершинам с положительным весом, тем, что останутся после reduce: до сжатия и
    // после него это одни и те же слагаемые в одном порядке.
    Vector3 closest() const {
        Vector3 point;
        for (int i = 0; i < count; ++i)
            if (weight[i] > 0) point += weight[i] * vertex[i].w;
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

// Ближайшая к началу координат точка отрезка ab: веса вершин.
inline void closestOnSegment(Vector3 a, Vector3 b, Real& wa, Real& wb) {
    const Vector3 ab = b - a;
    const Real t = -a.dot(ab) / ab.dot(ab);
    wb = t <= 0 ? 0 : t >= 1 ? 1 : t;
    wa = 1 - wb;
}

// Ближайшая к началу координат точка треугольника abc: веса вершин. Разбор областей Вороного вершин, рёбер и грани:
// Ericson, «Real-Time Collision Detection», раздел 5.1.5.
inline void closestOnTriangle(Vector3 a, Vector3 b, Vector3 c, Real& wa, Real& wb, Real& wc) {
    const auto setWeights = [&](Real ofA, Real ofB, Real ofC) {
        wa = ofA;
        wb = ofB;
        wc = ofC;
    };
    const Vector3 ab = b - a;
    const Vector3 ac = c - a;

    const Real d1 = -ab.dot(a);
    const Real d2 = -ac.dot(a);
    if (d1 <= 0 && d2 <= 0) return setWeights(1, 0, 0); // вершина a

    const Real d3 = -ab.dot(b);
    const Real d4 = -ac.dot(b);
    if (d3 >= 0 && d4 <= d3) return setWeights(0, 1, 0); // вершина b

    const Real vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) { // ребро ab
        const Real t = d1 / (d1 - d3);
        return setWeights(1 - t, t, 0);
    }

    const Real d5 = -ab.dot(c);
    const Real d6 = -ac.dot(c);
    if (d6 >= 0 && d5 <= d6) return setWeights(0, 0, 1); // вершина c

    const Real vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) { // ребро ac
        const Real t = d2 / (d2 - d6);
        return setWeights(1 - t, 0, t);
    }

    const Real va = d3 * d6 - d5 * d4;
    if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) { // ребро bc
        const Real t = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return setWeights(0, 1 - t, t);
    }

    const Real sum = va + vb + vc; // внутренность грани
    const Real v = vb / sum;
    const Real w = vc / sum;
    setWeights(1 - v - w, v, w);
}

// Тетраэдр: начало координат снаружи той грани, от которой оно лежит по другую сторону, чем противоположная
// вершина. Среди таких граней берётся ближайшая точка (Ericson, раздел 5.1.6). Ложь — начало координат внутри.
//
// Когда тела обращены друг к другу почти параллельными гранями, тетраэдр плоский: внутренности у него нет, а
// сторону противоположной вершины решает округление. Такая грань проверяется всегда, иначе шум объявляет
// перекрытием зазор в сантиметр.
inline bool closestOnTetrahedron(const Vector3 (&p)[4], Real* weight) {
    // Вершины грани, за ними — противоположная вершина.
    constexpr int kFaces[4][4] = {{0, 1, 2, 3}, {0, 3, 1, 2}, {0, 2, 3, 1}, {1, 3, 2, 0}};
    constexpr Real kRoundoff = 64 * kEpsilon;

    Real extent = 0; // квадрат наибольшего расстояния вершины до начала координат
    for (const Vector3& vertex : p) extent = std::max(extent, vertex.lengthSquare());

    Real bestDistance = -1;
    for (const auto& [i, j, k, opposite] : kFaces) {
        const Vector3 ab = p[j] - p[i];
        const Vector3 ac = p[k] - p[i];
        const Vector3 normal = ab.cross(ac);
        const Real originSide = -p[i].dot(normal);
        const Real oppositeSide = (p[opposite] - p[i]).dot(normal);
        // Округление нормали — от рёбер, а не от неё самой: у грани-иглы она много короче их произведения.
        const bool isFlat = oppositeSide * oppositeSide <=
                            kRoundoff * kRoundoff * ab.lengthSquare() * ac.lengthSquare() * extent;
        if (!isFlat && originSide * oppositeSide > 0) continue;

        Real candidate[4] = {0, 0, 0, 0};
        closestOnTriangle(p[i], p[j], p[k], candidate[i], candidate[j], candidate[k]);
        Vector3 point;
        for (int n = 0; n < 4; ++n) point += candidate[n] * p[n];

        const Real distance = point.dot(point);
        if (bestDistance < 0 || distance < bestDistance) {
            bestDistance = distance;
            std::copy_n(candidate, 4, weight);
        }
    }
    return bestDistance >= 0;
}

// Обновляет веса симплекса так, чтобы они задавали ближайшую к началу координат точку. Возвращает false, если начало
// координат лежит внутри тетраэдра: формы перекрылись.
inline bool solve(Simplex& s) {
    const Vector3 p[4] = {s.vertex[0].w, s.vertex[1].w, s.vertex[2].w, s.vertex[3].w};
    Real* w = s.weight;
    switch (s.count) {
    case 1: w[0] = 1; return true;
    case 2: closestOnSegment(p[0], p[1], w[0], w[1]); return true;
    case 3: closestOnTriangle(p[0], p[1], p[2], w[0], w[1], w[2]); return true;
    default: return closestOnTetrahedron(p, w);
    }
}

// Новая опорная точка next — в симплекс; v — ближайшая к началу точка. Ложь — расстояние не убыло, симплекс прежний.
// overlap — начало координат внутри тетраэдра: ядра перекрылись.
inline bool grow(Simplex& simplex, const Vertex& next, Vector3& v, bool& overlap) {
    if (simplex.contains(next.w)) return false;

    // Вершины до сжатия (reduce) не меняются: чтобы вернуть прежний симплекс, достаточно помнить их число и веса.
    const int count = simplex.count;
    const Real weight[4] = {simplex.weight[0], simplex.weight[1], simplex.weight[2], simplex.weight[3]};

    simplex.vertex[simplex.count++] = next;
    if (!solve(simplex)) return overlap = true;

    const Vector3 closer = simplex.closest();
    if (closer.dot(closer) >= v.dot(v)) {
        simplex.count = count;
        for (int i = 0; i < 4; ++i) simplex.weight[i] = weight[i];
        return false;
    }
    simplex.reduce();
    v = closer;
    return true;
}

// Симплекс застрял: у кромки цилиндра опорные точки соседние, треугольник из них — игла, и округление портит его
// веса. Точка v — выпуклая сумма вершин, сама точка разности, а на отрезке от неё к next расстояние убывает, пока v·v
// > v·w. Спуск продолжается с него.
inline bool restart(Simplex& simplex, const Vertex& next, Vector3& v) {
    Simplex pair;
    pair.vertex[0] = {v, simplex.pointOnA(), simplex.pointOnB()};
    pair.vertex[1] = next;
    pair.count = 2;
    closestOnSegment(v, next.w, pair.weight[0], pair.weight[1]);
    const Vector3 closer = pair.closest();
    if (closer.dot(closer) >= v.dot(v)) return false;
    pair.reduce();
    simplex = pair;
    v = closer;
    return true;
}

} // namespace kp::gjk
