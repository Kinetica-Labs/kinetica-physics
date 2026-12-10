#pragma once
// GJK на простых данных форм (ShapeData, collision/shapes/Support.h): одна реализация для CPU (closestPoints, Gjk.h)
// и видеокарты (gpu/) — ответ карты совпадает с CPU бит в бит. Устройство алгоритма и источники — шапка Gjk.h.

#include <collision/shapes/Support.h>
#include <math/Transform.h>

#include <algorithm>
#include <limits>

namespace kp {

// Ближайшие точки двух форм (closestPoints, closestPointsOf).
struct ClosestPoints {
    // Расстояние между поверхностями форм, с учётом радиусов. Отрицательное — скруглённые
    // оболочки перекрылись. У двух точечных ядер глубина известна и при совпадении центров.
    Real distance = 0;
    Vector3 onA, onB; // ближайшие точки поверхностей, мир
    Vector3 normal;   // единичная, от A к B
    // Неразрешённое касание или перекрытие ядер. Для двух точечных ядер глубина известна
    // и флаг остаётся false даже при совпадении центров (нормаль тогда не единственна).
    // При true расстояние и нормаль не определены, для многогранников
    // дальше работает теорема о разделяющей оси (Sat.h). У пары с цилиндром так бывает только при
    // перекрытии глубже самого цилиндра: его ядро ужимается, пока глубина не найдётся (closestPointsOf).
    bool coresOverlap = false;
    int iterations = 0;
    // Формы дальше запрошенного предела (closestPoints, farther): это доказано, точки и нормаль не досчитаны, а distance —
    // нижняя граница расстояния между поверхностями (опорная плоскость последнего шага спуска), не меньше farther.
    bool beyond = false;
    // При beyond — нормаль той опорной плоскости (вектор v спуска) в осях A, не единичная: по ней граница пересчитывается при других позах
    // (SeparationMemory, одна пара опорных точек вместо спуска). Без beyond — ноль.
    Vector3 axis;
};

namespace gjk {

// Вершина симплекса: точка разности w = a − b и породившие её точки тел.
struct Vertex {
    Vector3 w, a, b;
};

struct Simplex {
    Vertex vertex[4];
    Real weight[4] = {0, 0, 0, 0}; // барицентрические веса ближайшей к началу точки
    int count = 0;

    // Ближайшая точка — по вершинам с положительным весом, тем, что останутся после reduce: до сжатия и
    // после него это одни и те же слагаемые в одном порядке.
    Vector3 closest() const {
        Vector3 v;
        for (int i = 0; i < count; ++i)
            if (weight[i] > 0) v += weight[i] * vertex[i].w;
        return v;
    }
    // Оставляет только вершины с ненулевым весом: они несут ближайшую точку.
    void reduce() {
        int kept = 0;
        for (int i = 0; i < count; ++i)
            if (weight[i] > 0) vertex[kept] = vertex[i], weight[kept] = weight[i], ++kept;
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

// Ближайшая к началу координат точка треугольника abc: веса вершин.
// Разбор областей Вороного вершин, рёбер и грани: Ericson, «Real-Time Collision Detection»,
// раздел 5.1.5.
inline void closestOnTriangle(Vector3 a, Vector3 b, Vector3 c, Real& wa, Real& wb, Real& wc) {
    const Vector3 ab = b - a, ac = c - a;
    const Real d1 = -ab.dot(a), d2 = -ac.dot(a);
    if (d1 <= 0 && d2 <= 0) return void((wa = 1, wb = 0, wc = 0)); // область вершины a
    const Real d3 = -ab.dot(b), d4 = -ac.dot(b);
    if (d3 >= 0 && d4 <= d3) return void((wa = 0, wb = 1, wc = 0)); // вершина b
    const Real vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) { // ребро ab
        wb = d1 / (d1 - d3);
        return void((wa = 1 - wb, wc = 0));
    }
    const Real d5 = -ab.dot(c), d6 = -ac.dot(c);
    if (d6 >= 0 && d5 <= d6) return void((wa = 0, wb = 0, wc = 1)); // вершина c
    const Real vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) { // ребро ac
        wc = d2 / (d2 - d6);
        return void((wa = 1 - wc, wb = 0));
    }
    const Real va = d3 * d6 - d5 * d4;
    if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) { // ребро bc
        wc = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return void((wa = 0, wb = 1 - wc));
    }
    const Real sum = va + vb + vc; // внутренность грани
    wb = vb / sum, wc = vc / sum, wa = 1 - wb - wc;
}

// Обновляет веса симплекса так, чтобы они задавали ближайшую к началу координат точку.
// Возвращает false, если начало координат лежит внутри тетраэдра: формы перекрылись.
inline bool solve(Simplex& s) {
    const Vector3 a = s.vertex[0].w, b = s.vertex[1].w, c = s.vertex[2].w, d = s.vertex[3].w;
    Real* w = s.weight;
    if (s.count == 1) return w[0] = 1, true;
    if (s.count == 2) return closestOnSegment(a, b, w[0], w[1]), true;
    if (s.count == 3) return closestOnTriangle(a, b, c, w[0], w[1], w[2]), true;

    // Тетраэдр: начало координат снаружи той грани, от которой оно лежит по другую сторону, чем
    // противоположная вершина. Среди таких граней берётся ближайшая точка (Ericson, раздел 5.1.6).
    //
    // Когда тела обращены друг к другу почти параллельными гранями, четыре опорные точки лежат
    // почти в одной плоскости и тетраэдр плоский. У плоского тетраэдра нет внутренности, а знак
    // «по какую сторону противоположная вершина» решается округлением; такая грань проверяется
    // всегда, иначе шум объявляет перекрытием зазор в сантиметр.
    const int faces[4][4] = {{0, 1, 2, 3}, {0, 3, 1, 2}, {0, 2, 3, 1}, {1, 3, 2, 0}};
    const Vector3 p[4] = {a, b, c, d};
    Real extent = 0;
    for (const Vector3& vertex : p) extent = std::max(extent, vertex.length());
    Real bestDistance = -1, best[4] = {0, 0, 0, 0};
    for (const int* f : faces) {
        const Vector3 normal = (p[f[1]] - p[f[0]]).cross(p[f[2]] - p[f[0]]);
        const Real origin = -p[f[0]].dot(normal), opposite = (p[f[3]] - p[f[0]]).dot(normal);
        const bool flat = abs(opposite) <= 64 * kEpsilon * normal.length() * extent;
        if (!flat && origin * opposite > 0) continue; // начало с той же стороны, что и противоположная вершина
        Real candidate[4] = {0, 0, 0, 0};
        closestOnTriangle(p[f[0]], p[f[1]], p[f[2]], candidate[f[0]], candidate[f[1]], candidate[f[2]]);
        Vector3 point;
        for (int i = 0; i < 4; ++i) point += candidate[i] * p[i];
        const Real distance = point.dot(point);
        if (bestDistance < 0 || distance < bestDistance) {
            bestDistance = distance;
            for (int i = 0; i < 4; ++i) best[i] = candidate[i];
        }
    }
    if (bestDistance < 0) return false;
    for (int i = 0; i < 4; ++i) w[i] = best[i];
    return true;
}

// Запас, с которым нижняя граница расстояния обязана превысить предел: ошибка округления расстояния GJK —
// порядка 1e-13 м, поэтому пара, отвергнутая по границе, отвергается и полным счётом.
constexpr Real kBeyondMargin = Real(1e-9);

struct CurrentProjection {
    Real operator()(Real lower, Vector3) const { return lower; }
};

// Минимум проекции A−B вдоль оси на всём отрезке относительного переноса.
// displacement в осях A, м. Ось спуска не нормируется.
struct SweptProjection {
    Vector3 displacement;
    Real operator()(Real lower, Vector3 axis) const { return lower + std::min(Real(0), axis.dot(displacement)); }
};

// Спуск GJK: симплекс и ближайшая к началу координат точка v разности ядер. Ложь — ядра перекрылись.
// apart — расстояние между ядрами, дальше которого точный ответ не нужен; result.beyond — оно превышено, а result.distance —
// нижняя граница расстояния между ядрами, по которой это доказано.
//
// Опорная точка w = support(−v) даёт нижнюю границу расстояния: вся разность ядер лежит по ту сторону
// плоскости через w с нормалью v, то есть не ближе v·w / |v| к началу координат (van den Bergen, «Collision
// Detection in Interactive 3D Environments», 2003, раздел 4.3.4).
template <class Support, class Projection = CurrentProjection>
bool descend(Support&& support, Simplex& simplex, Vector3& v, ClosestPoints& result, Real apart, Projection projection = {}) {
    // Квадрат длины, ниже которого v считается нулём: относительно размера самой разности.
    Real scale = v.dot(v);
    for (result.iterations = 1; result.iterations <= 64; ++result.iterations) {
        if (v.dot(v) <= kEpsilon * kEpsilon * scale) return false;
        const Vertex next = support(-v);
        const Real along = v.dot(next.w);
        const Real lower = projection(along, v);
        if (lower > 0 && lower * lower > apart * apart * v.dot(v)) return result.axis = v, result.distance = along / v.length(), result.beyond = true, true;
        scale = std::max(scale, next.w.dot(next.w));
        // v·v − v·w — насколько новая опорная точка ближе к началу вдоль v. Если продвижения
        // нет, v уже ближайшая точка разности.
        if (v.dot(v) - v.dot(next.w) <= 64 * kEpsilon * v.dot(v)) break;
        // Опорная точка, которая уже есть в симплексе, ничего не добавит: дальше только цикл.
        bool repeated = false;
        for (int i = 0; i < simplex.count; ++i)
            repeated = repeated || (next.w.x == simplex.vertex[i].w.x && next.w.y == simplex.vertex[i].w.y &&
                                    next.w.z == simplex.vertex[i].w.z);
        if (repeated) break;
        // Прежний симплекс понадобится, только если расстояние не убудет. Вершины до сжатия (reduce) не
        // меняются, поэтому помнить достаточно их число и веса, а не копировать симплекс на каждом шаге.
        const int count = simplex.count;
        const Real weight[4] = {simplex.weight[0], simplex.weight[1], simplex.weight[2], simplex.weight[3]};
        simplex.vertex[simplex.count++] = next;
        if (!solve(simplex)) return false;
        const Vector3 closer = simplex.closest();
        // Расстояние обязано убывать. Если из-за округления оно не убыло, лучший ответ — прежний.
        if (closer.dot(closer) >= v.dot(v)) {
            simplex.count = count;
            for (int i = 0; i < 4; ++i) simplex.weight[i] = weight[i];
            break;
        }
        simplex.reduce();
        v = closer;
    }
    return true;
}

// Для точечных ядер d = |cB − cA| − rA − rB, включая совпадающие центры.
inline ClosestPoints pointCoreGap(const ShapeData& a, Vector3 ca, const ShapeData& b, Vector3 cb, Real farther) {
    Vector3 delta = cb - ca;
    Real factor = 1;
    if (!isFinite(delta.x) || !isFinite(delta.y) || !isFinite(delta.z)) {
        delta = Real(0.5) * cb - Real(0.5) * ca;
        factor = 2;
    }
    const Real scale = std::max({abs(delta.x), abs(delta.y), abs(delta.z)});
    ClosestPoints result;
    if (scale == 0) {
        // Любая единичная нормаль допустима. При разных радиусах обмен тел меняет знак.
        result.normal = {0, a.radius >= b.radius ? Real(1) : Real(-1), 0};
        result.distance = -a.radius - b.radius;
    } else {
        // Нормируем до возведения в квадрат, даже если scale — субнормальное число.
        const Vector3 scaled{delta.x / scale, delta.y / scale, delta.z / scale};
        const Real length = scaled.length();
        result.normal = (1 / length) * scaled;
        const Real span = factor * length;
        result.distance = scale <= std::numeric_limits<Real>::max() / span
                        ? (scale * span - a.radius) - b.radius
                        : scale * ((span - a.radius / scale) - b.radius / scale);
    }
    result.beyond = result.distance > farther + kBeyondMargin;
    result.onA = ca + a.radius * result.normal;
    result.onB = cb - b.radius * result.normal;
    return result;
}

// Расстояние между ядрами как они есть; farther — предел расстояния между поверхностями (closestPoints).
template <class Projection = CurrentProjection>
inline ClosestPoints betweenCores(const ShapeData& a, const Vector3* va, const Transform& poseA, const ShapeData& b, const Vector3* vb, const Transform& poseB, Real farther, Projection projection = {}) {
    // Вся работа идёт в осях тела A: там числа порядка размеров тел, а не их удалённости от
    // начала координат. В мир переводится только ответ.
    const Transform toB = poseA.relative(poseB);

    // Опорная точка разности в направлении d: самая далёкая точка A вдоль d минус самая далёкая
    // точка B вдоль −d.
    const auto support = [&](Vector3 d) {
        const Vector3 onA = supportOf(a, va, d);
        const Vector3 onB = toB.point(supportOf(b, vb, toB.localDirection(-d)));
        return Vertex{onA - onB, onA, onB};
    };

    Simplex simplex;
    simplex.vertex[0] = support(toB.position);
    simplex.weight[0] = 1;
    simplex.count = 1;
    Vector3 v = simplex.vertex[0].w;
    const Real squared = v.lengthSquare();
    if ((squared < std::numeric_limits<Real>::min() || !isFinite(squared)) && hasPointCore(a, va) && hasPointCore(b, vb))
        return pointCoreGap(a, poseA.position, b, poseB.position, farther);

    ClosestPoints result;
    if (!descend(support, simplex, v, result, farther + a.radius + b.radius + kBeyondMargin, projection)) return result.coresOverlap = true, result;
    if (result.beyond) return result.distance -= a.radius + b.radius, result;

    const Real coreDistance = v.length();
    if (coreDistance == 0) return result.coresOverlap = true, result;
    const Vector3 normal = (-1 / coreDistance) * v; // v направлен от B к A
    Vector3 onA, onB;
    for (int i = 0; i < simplex.count; ++i) {
        onA += simplex.weight[i] * simplex.vertex[i].a;
        onB += simplex.weight[i] * simplex.vertex[i].b;
    }
    result.normal = poseA.direction(normal);
    result.onA = poseA.point(onA + a.radius * normal);
    result.onB = poseA.point(onB + -b.radius * normal);
    result.distance = coreDistance - a.radius - b.radius;
    return result;
}

constexpr Real kCoreShrink = Real(1e-6); // м: первое ужатие, допуск перекрытия

} // namespace gjk

// У цилиндра ядро — он сам или почти он сам, поэтому его ядро перекрывается с другим телом при
// первом же касании, и глубина пропадает именно тогда, когда она нужна: острый цилиндр, лежащий
// на грани, «перекрыт» всегда. Глубину возвращает то же ядро, ужатое на shrink: ужатый цилиндр со
// скруглением на shrink больше — та же форма, кроме кромки, которая скруглена сильнее. Пока
// перекрытие мельче shrink, ужатые ядра разделены и расстояние между ними известно; отличие от
// настоящей формы — не больше 0,41 shrink и только у кромки. Если мало — ужатие растёт.
inline ClosestPoints closestPointsOf(const ShapeData& a, const Vector3* va, const Transform& poseA, const ShapeData& b, const Vector3* vb, const Transform& poseB,
                                     Real farther) {
    ClosestPoints result = gjk::betweenCores(a, va, poseA, b, vb, poseB, farther);
    const bool cylinderA = a.kind == ShapeKind::Cylinder, cylinderB = b.kind == ShapeKind::Cylinder;
    if (!result.coresOverlap || (!cylinderA && !cylinderB)) return result;
    // Ужать ядро можно не больше чем до девяти десятых его меньшего размера.
    const auto limit = [](const ShapeData& c, bool cylinder) { return cylinder ? Real(0.9) * std::min(c.halfLength, c.coreRadius) : Real(0); };
    const auto shrunk = [](const ShapeData& c, Real by) { return cylinderData(c.halfLength + c.radius, c.coreRadius + c.radius, c.radius + by); };
    for (Real shrink = gjk::kCoreShrink;; shrink *= 8) {
        const Real byA = std::min(shrink, limit(a, cylinderA)), byB = std::min(shrink, limit(b, cylinderB));
        const ShapeData smallerA = cylinderA ? shrunk(a, byA) : a, smallerB = cylinderB ? shrunk(b, byB) : b;
        const int spent = result.iterations;
        result = gjk::betweenCores(smallerA, va, poseA, smallerB, vb, poseB, farther);
        result.iterations += spent;
        if (!result.coresOverlap || (shrink >= limit(a, cylinderA) && shrink >= limit(b, cylinderB))) return result;
    }
}

} // namespace kp
