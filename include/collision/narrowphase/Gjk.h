#pragma once
// Расстояние между двумя выпуклыми телами: алгоритм GJK (Gilbert, Johnson, Keerthi, 1988). Симплекс в разности тел
// A − B шаг за шагом сдвигается к началу координат, пока не станет ближайшим.
// Один код для процессора (ClosestPoints.h) и видеокарты (gpu/), ответ одинаков до бита.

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
    // Формы дальше запрошенного предела (closestPoints, farther): это доказано, точки
    // и нормаль не досчитаны, а distance — нижняя граница расстояния между
    // поверхностями (опорная плоскость последнего шага спуска), не меньше farther.
    bool beyond = false;
    // При beyond — нормаль той опорной плоскости (вектор v спуска) в осях A, не
    // единичная: по ней граница пересчитывается при других позах (одна
    // пара опорных точек вместо спуска). Без beyond — ноль.
    Vector3 axis;
};

// Симплекс прошлого кадра номерами опорных точек обеих форм. За кадр тела сдвигаются мало, и ближайшие
// точки обычно лежат на тех же чертах: спуск с него кончается за один-два шага вместо десятка (Box3D,
// b3SimplexCache). Ответ от него не зависит: любые точки форм — законное начало спуска.
struct SimplexCache {
    static constexpr SupportId kNone = 0xffff;
    SupportId a[3] = {kNone, kNone, kNone}, b[3] = {kNone, kNone, kNone};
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

// Ближайшая к началу координат точка треугольника abc: веса вершин.
// Разбор областей Вороного вершин, рёбер и грани: Ericson, «Real-Time Collision Detection»,
// раздел 5.1.5.
inline void closestOnTriangle(Vector3 a, Vector3 b, Vector3 c, Real& wa, Real& wb, Real& wc) {
    const Vector3 ab = b - a;
    const Vector3 ac = c - a;
    const Real d1 = -ab.dot(a);
    const Real d2 = -ac.dot(a);
    if (d1 <= 0 && d2 <= 0) return void((wa = 1, wb = 0, wc = 0)); // область вершины a
    const Real d3 = -ab.dot(b);
    const Real d4 = -ac.dot(b);
    if (d3 >= 0 && d4 <= d3) return void((wa = 0, wb = 1, wc = 0)); // вершина b
    const Real vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) { // ребро ab
        wb = d1 / (d1 - d3);
        return void((wa = 1 - wb, wc = 0));
    }
    const Real d5 = -ab.dot(c);
    const Real d6 = -ac.dot(c);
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
    wb = vb / sum;
    wc = vc / sum;
    wa = 1 - wb - wc;
}

// Обновляет веса симплекса так, чтобы они задавали ближайшую к началу координат точку.
// Возвращает false, если начало координат лежит внутри тетраэдра: формы перекрылись.
inline bool solve(Simplex& s) {
    const Vector3 a = s.vertex[0].w;
    const Vector3 b = s.vertex[1].w;
    const Vector3 c = s.vertex[2].w;
    const Vector3 d = s.vertex[3].w;
    Real* w = s.weight;
    if (s.count == 1) {
        w[0] = 1;
        return true;
    }
    if (s.count == 2) {
        closestOnSegment(a, b, w[0], w[1]);
        return true;
    }
    if (s.count == 3) {
        closestOnTriangle(a, b, c, w[0], w[1], w[2]);
        return true;
    }

    // Тетраэдр: начало координат снаружи той грани, от которой оно лежит по другую сторону, чем
    // противоположная вершина. Среди таких граней берётся ближайшая точка (Ericson, раздел 5.1.6).
    //
    // Когда тела обращены друг к другу почти параллельными гранями, четыре опорные точки лежат
    // почти в одной плоскости и тетраэдр плоский. У плоского тетраэдра нет внутренности, а знак
    // «по какую сторону противоположная вершина» решается округлением; такая грань проверяется
    // всегда, иначе шум объявляет перекрытием зазор в сантиметр.
    const int faces[4][4] = {{0, 1, 2, 3}, {0, 3, 1, 2}, {0, 2, 3, 1}, {1, 3, 2, 0}};
    const Vector3 p[4] = {a, b, c, d};
    Real extent = 0; // квадрат наибольшего расстояния вершины до начала координат
    for (const Vector3& vertex : p) extent = std::max(extent, vertex.lengthSquare());
    Real bestDistance = -1;
    Real best[4] = {0, 0, 0, 0};
    for (const int* f : faces) {
        const Vector3 ab = p[f[1]] - p[f[0]];
        const Vector3 ac = p[f[2]] - p[f[0]];
        const Vector3 normal = ab.cross(ac);
        const Real origin = -p[f[0]].dot(normal);
        const Real opposite = (p[f[3]] - p[f[0]]).dot(normal);
        // Округление нормали — от рёбер, а не от неё самой: у грани-иглы она много короче их произведения.
        const bool flat = opposite * opposite <=
                          (64 * kEpsilon) * (64 * kEpsilon) * ab.lengthSquare() * ac.lengthSquare() * extent;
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

// Новая опорная точка next — в симплекс; v — ближайшая к началу точка. Ложь — расстояние не
// убыло, симплекс прежний. overlap — начало координат внутри тетраэдра: ядра перекрылись.
inline bool grow(Simplex& simplex, const Vertex& next, Vector3& v, bool& overlap) {
    for (int i = 0; i < simplex.count; ++i)
        if (next.w.x == simplex.vertex[i].w.x && next.w.y == simplex.vertex[i].w.y && next.w.z == simplex.vertex[i].w.z)
            return false;
    // Вершины до сжатия (reduce) не меняются: чтобы вернуть
    // прежний симплекс, достаточно помнить их число и веса.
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

// Симплекс застрял: у кромки цилиндра опорные точки соседние, треугольник из них — игла, и
// округление портит его веса. Точка v — выпуклая сумма вершин, сама точка разности, а на
// отрезке от неё к next расстояние убывает, пока v·v > v·w. Спуск продолжается с него.
inline bool restart(Simplex& simplex, const Vertex& next, Vector3& v) {
    Simplex pair;
    pair.vertex[0].w = v;
    pair.vertex[1] = next;
    pair.count = 2;
    for (int i = 0; i < simplex.count; ++i) {
        pair.vertex[0].a += simplex.weight[i] * simplex.vertex[i].a;
        pair.vertex[0].b += simplex.weight[i] * simplex.vertex[i].b;
    }
    closestOnSegment(v, next.w, pair.weight[0], pair.weight[1]);
    const Vector3 closer = pair.closest();
    if (closer.dot(closer) >= v.dot(v)) return false;
    pair.reduce();
    simplex = pair;
    v = closer;
    return true;
}

// Предел шагов спуска. У кромки цилиндра в десятке микрон от другого
// тела их нужно до сотни; при 64 нормаль не досчитывалась.
constexpr int kDescentLimit = 128;

// Спуск GJK: симплекс и ближайшая к началу координат точка v разности ядер. Ложь — ядра перекрылись.
// apart — расстояние между ядрами, дальше которого точный ответ не нужен; result.beyond — оно превышено,
// а result.distance — нижняя граница расстояния между ядрами, по которой это доказано.
//
// Опорная точка w = support(−v) даёт нижнюю границу расстояния: вся разность ядер лежит по ту сторону
// плоскости через w с нормалью v, то есть не ближе v·w / |v| к началу координат (van den Bergen, «Collision
// Detection in Interactive 3D Environments», 2003, раздел 4.3.4).
//
// enough — доля v·v, продвижение меньше которой — конец: на гладкой кромке
// цилиндра спуск сходится постепенно, и последние знаки стоят половины шагов.
template<class Support> bool descend(Support&& support, Simplex& simplex, Vector3& v, ClosestPoints& result, Real apart,
                                     Real enough = 64 * kEpsilon) {
    // Квадрат длины, ниже которого v считается нулём: относительно размера самой разности.
    Real scale = v.dot(v);
    for (int i = 0; i < simplex.count; ++i) scale = std::max(scale, simplex.vertex[i].w.dot(simplex.vertex[i].w));
    for (result.iterations = 1; result.iterations <= kDescentLimit; ++result.iterations) {
        if (v.dot(v) <= kEpsilon * kEpsilon * scale) return false;
        const Vertex next = support(-v);
        const Real along = v.dot(next.w);
        if (along > 0 && along * along > apart * apart * v.dot(v)) {
            result.axis = v;
            result.distance = along / v.length();
            result.beyond = true;
            return true;
        }
        scale = std::max(scale, next.w.dot(next.w));
        // v·v − v·w — насколько новая опорная точка ближе к началу вдоль v. Если продвижения
        // нет, v уже ближайшая точка разности.
        const Real advance = v.dot(v) - v.dot(next.w);
        if (advance <= enough * v.dot(v)) break;
        bool overlap = false;
        if (grow(simplex, next, v, overlap)) {
            if (overlap) return false;
            continue;
        }
        // Расстояние не убыло. Продвижение мельче округления v·w —
        // ответ найден; иначе врёт симплекс, а не граница.
        if (advance <= 64 * kEpsilon * sqrt(v.dot(v) * scale) || !restart(simplex, next, v)) break;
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

// Номер точки p формы — той, что вернул supportOf.
inline SupportId supportId(const ShapeData& shape, const Vector3* vertices, Vector3 p) {
    switch (shape.kind) {
    case ShapeKind::Segment:
        return p.y < 0 ? 0 : 1;
    case ShapeKind::Cylinder:
        return rimId(p);
    case ShapeKind::Hull: {
        int nearest = 0;
        for (int i = 1; i < shape.vertexCount; ++i)
            if ((vertices[shape.firstVertex + i] - p).lengthSquare() <
                (vertices[shape.firstVertex + nearest] - p).lengthSquare())
                nearest = i;
        return SupportId(nearest);
    }
    default:
        return 0;
    }
}

inline void remember(SimplexCache& cache, const Simplex& simplex, const ShapeData& a, const Vector3* va,
                     const ShapeData& b, const Vector3* vb, const Transform& toB) {
    cache = {};
    for (int i = 0; i < std::min(simplex.count, 3); ++i) {
        cache.a[i] = supportId(a, va, simplex.vertex[i].a);
        cache.b[i] = supportId(b, vb, toB.localPoint(simplex.vertex[i].b));
    }
}

// Симплекс из памяти в нынешних позах и ближайшая к началу
// точка v; ложь — память пуста или симплекс выродился.
inline bool recall(const SimplexCache& cache, Simplex& simplex, Vector3& v, const ShapeData& a, const Vector3* va,
                   const ShapeData& b, const Vector3* vb, const Transform& toB) {
    for (simplex.count = 0; simplex.count < 3 && cache.a[simplex.count] != SimplexCache::kNone; ++simplex.count) {
        const Vector3 onA = supportAt(a, va, cache.a[simplex.count]);
        const Vector3 onB = toB.point(supportAt(b, vb, cache.b[simplex.count]));
        simplex.vertex[simplex.count] = {onA - onB, onA, onB};
    }
    if (simplex.count == 0) return false;
    solve(simplex);
    v = simplex.closest();
    simplex.reduce();
    return simplex.count > 0 && isFinite(v.x) && isFinite(v.y) && isFinite(v.z);
}

// Расстояние между ядрами как они есть; farther — предел расстояния между поверхностями (closestPoints).
inline ClosestPoints betweenCores(const ShapeData& a, const Vector3* va, const Transform& poseA, const ShapeData& b,
                                  const Vector3* vb, const Transform& poseB, Real farther,
                                  SimplexCache* cache = nullptr) {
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
    Vector3 v;
    if (!cache || !recall(*cache, simplex, v, a, va, b, vb, toB)) {
        simplex.vertex[0] = support(toB.position);
        simplex.weight[0] = 1;
        simplex.count = 1;
        v = simplex.vertex[0].w;
    }
    const Real squared = v.lengthSquare();
    if ((squared < std::numeric_limits<Real>::min() || !isFinite(squared)) && hasPointCore(a, va) &&
        hasPointCore(b, vb))
        return pointCoreGap(a, poseA.position, b, poseB.position, farther);

    ClosestPoints result;
    if (!descend(support, simplex, v, result, farther + a.radius + b.radius + kBeyondMargin)) {
        result.coresOverlap = true;
        return result;
    }
    if (cache) remember(*cache, simplex, a, va, b, vb, toB);
    if (result.beyond) {
        result.distance -= a.radius + b.radius;
        return result;
    }

    const Real coreDistance = v.length();
    if (coreDistance == 0) {
        result.coresOverlap = true;
        return result;
    }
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

// Ответ для ужатых форм — на настоящих: у кромки ужатая форма отстоит от настоящей, и
// её зазор бывал положительным при перекрытии в миллиметр. Зазор вдоль n между опорными
// плоскостями настоящих форм не больше расстояния между ними.
inline void measureOnSurfaces(ClosestPoints& result, const ShapeData& a, const Vector3* va, const Transform& poseA,
                              const ShapeData& b, const Vector3* vb, const Transform& poseB) {
    const Vector3 n = result.normal;
    const auto outward = [&](const ShapeData& shape, const Vector3* vertices, const Transform& pose, Vector3 d,
                             Vector3 on) {
        return d.dot(pose.point(supportOf(shape, vertices, pose.localDirection(d))) - on) + shape.radius;
    };
    result.onA += outward(a, va, poseA, n, result.onA) * n;
    result.onB -= outward(b, vb, poseB, -1 * n, result.onB) * n;
    result.distance = n.dot(result.onB - result.onA);
}

} // namespace gjk

// У цилиндра ядро — он сам или почти он сам, поэтому его ядро перекрывается с другим телом при
// первом же касании, и глубина пропадает именно тогда, когда она нужна: острый цилиндр, лежащий
// на грани, «перекрыт» всегда. Глубину возвращает то же ядро, ужатое на shrink: ужатый цилиндр со
// скруглением на shrink больше — та же форма, кроме кромки, которая скруглена сильнее. Пока
// перекрытие мельче shrink, ужатые ядра разделены и нормаль между ними известна; глубина вдоль неё
// меряется уже на настоящих формах (measureOnSurfaces). Если мало — ужатие растёт.
inline ClosestPoints closestPointsOf(const ShapeData& a, const Vector3* va, const Transform& poseA, const ShapeData& b,
                                     const Vector3* vb, const Transform& poseB, Real farther,
                                     SimplexCache* cache = nullptr) {
    ClosestPoints result = gjk::betweenCores(a, va, poseA, b, vb, poseB, farther, cache);
    const bool cylinderA = a.kind == ShapeKind::Cylinder;
    const bool cylinderB = b.kind == ShapeKind::Cylinder;
    if (!result.coresOverlap || (!cylinderA && !cylinderB)) return result;
    // Ужать ядро можно не больше чем до девяти десятых его меньшего размера.
    const auto limit = [](const ShapeData& c, bool cylinder) {
        return cylinder ? Real(0.9) * std::min(c.halfLength, c.coreRadius) : Real(0);
    };
    const auto shrunk = [](const ShapeData& c, Real by) {
        return cylinderData(c.halfLength + c.radius, c.coreRadius + c.radius, c.radius + by);
    };
    for (Real shrink = gjk::kCoreShrink;; shrink *= 8) {
        const Real byA = std::min(shrink, limit(a, cylinderA));
        const Real byB = std::min(shrink, limit(b, cylinderB));
        const ShapeData smallerA = cylinderA ? shrunk(a, byA) : a;
        const ShapeData smallerB = cylinderB ? shrunk(b, byB) : b;
        const int spent = result.iterations;
        // Без предела: ужатая форма дальше настоящей, и «дальше предела» о ней ничего не доказывает.
        result = gjk::betweenCores(smallerA, va, poseA, smallerB, vb, poseB, std::numeric_limits<Real>::infinity(),
                                   cache);
        result.iterations += spent;
        if (!result.coresOverlap) gjk::measureOnSurfaces(result, a, va, poseA, b, vb, poseB);
        if (!result.coresOverlap || (shrink >= limit(a, cylinderA) && shrink >= limit(b, cylinderB))) return result;
    }
}

} // namespace kp
