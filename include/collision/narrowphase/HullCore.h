#pragma once
// Теорема о разделяющей оси для двух выпуклых многогранников на простых данных (HullView): одна реализация для CPU
// (Sat.cpp) и видеокарты (gpu/) — устройство и источники в шапке Sat.h. Многогранник уже перенесён в общие оси
// (TransformedView); массивы вершин и нормалей даёт вызывающий: CPU — по размеру тела, карта — постоянной ёмкости.

#include <collision/shapes/HullView.h>
#include <math/Transform.h>

#include <algorithm>
#include <cstdint>
#include <limits>

namespace kp {

// Многогранник в общих осях пары: вершины и нормали граней уже повёрнуты.
struct TransformedView {
    HullView shape;
    const Vector3* vertices = nullptr;
    const Vector3* normals = nullptr;
    Vector3 centre;

    // Самая далёкая вершина в направлении d; при равенстве — с меньшим номером.
    Vector3 support(Vector3 d) const {
        int best = 0;
        Real most = vertices[0].dot(d);
        for (int i = 1; i < shape.vertexCount; ++i)
            if (const Real along = vertices[i].dot(d); along > most) most = along, best = i;
        return vertices[best];
    }
    // Любая точка грани: её первая вершина.
    Vector3 pointOnFace(int face) const { return vertices[shape.loops[shape.faces[face].first]]; }
};

// Вершины и нормали hull в позе pose — в массивы вызывающего (не меньше vertexCount и faceCount).
inline TransformedView transformedView(const HullView& hull, const Transform& pose, Vector3* vertices, Vector3* normals) {
    for (int i = 0; i < hull.vertexCount; ++i) vertices[i] = pose.point(hull.vertices[i]);
    for (int f = 0; f < hull.faceCount; ++f) normals[f] = pose.direction(hull.faces[f].normal);
    return {hull, vertices, normals, pose.position};
}

// Многогранник в своих осях, без поворотов: вершины — его же массив, нормали граней — копия в normals (не меньше faceCount).
// Числа те же, что у transformedView в позе Transform{}, кроме знака нулевой координаты — ответ тот же бит в бит.
inline TransformedView localView(const HullView& hull, Vector3* normals) {
    for (int f = 0; f < hull.faceCount; ++f) normals[f] = hull.faces[f].normal;
    return {hull, hull.vertices, normals, Vector3{}};
}

// Ось грани тела B или пары рёбер принимается, только если она лучше оси грани тела A больше чем
// на этот запас. У параллельных граней оси совпадают с точностью до округления, и без запаса
// выбор прыгал бы между ними от шага к шагу — а с ним и номера точек контакта.
constexpr Real kFacePreference = Real(1e-9); // м

struct SeparatingAxis {
    enum class Kind { FaceA, FaceB, EdgePair };
    Kind kind = Kind::FaceA;
    // Положительное — зазор вдоль оси (тела разделены, но это не расстояние между ними:
    // расстояние даёт Gjk.h). Отрицательное — глубина перекрытия.
    Real separation = 0;
    Vector3 normal;      // единичная, от A к B, мир
    int featureA = 0; // грань A; для пары рёбер — ребро A
    int featureB = 0; // грань B; для пары рёбер — ребро B
};

namespace sat {

// Лучшая ось среди нормалей граней тела `of`: зазор вдоль нормали грани равен расстоянию от
// плоскости грани до самой глубокой вершины другого тела.
struct FaceChoice {
    int face;
    Real gap;
    Real maximum;
};

inline Real axisRoundoff(const TransformedView& a, const TransformedView& b) {
    return 64 * kEpsilon * (a.shape.boundingRadius + b.shape.boundingRadius + (a.centre - b.centre).length());
}

inline FaceChoice faceAxis(const TransformedView& of, const TransformedView& other, Real tie) {
    const auto gap = [&](int i) {
        const Vector3 n = of.normals[i];
        return n.dot(other.support(-n) - of.pointOnFace(i));
    };
    // Самое дорогое здесь — опорная вершина (перебор всех вершин другого тела), поэтому сначала оценка: зазор вдоль нормали n не
    // больше n · (x − p) для любой точки x другого тела. x — его опорная вершина вдоль грани, перед которой дальше всего его центр;
    // грань с оценкой ниже её зазора больше чем на 4 tie не станет ни ответом, ни соперником в пределах tie, и её зазор не считается:
    // ответ и maximum те же, что у перебора всех граней (у части кольца из 36 граней остаются единицы).
    int guess = 0;
    Real front = -std::numeric_limits<Real>::infinity();
    for (int i = 0; i < of.shape.faceCount; ++i)
        if (const Real r = of.normals[i].dot(other.centre - of.pointOnFace(i)); r > front) front = r, guess = i;
    const Vector3 deep = other.support(-of.normals[guess]);
    const Real floor = of.normals[guess].dot(deep - of.pointOnFace(guess)) - 4 * tie;
    const auto counted = [&](int i) { return of.normals[i].dot(deep - of.pointOnFace(i)) >= floor; };
    int best = -1;
    Real maximum = -std::numeric_limits<Real>::infinity(), runnerUp = maximum;
    for (int i = 0; i < of.shape.faceCount; ++i) {
        if (!counted(i)) continue;
        const Real s = gap(i);
        if (s > maximum) {
            runnerUp = maximum;
            maximum = s;
            best = i;
        } else runnerUp = std::max(runnerUp, s);
    }
    if (maximum - runnerUp > tie) return {best, maximum, maximum};
    // При равенстве в пределах округления выбираем первую наружную грань, иначе первый шов.
    FaceChoice first{-1, 0, maximum};
    for (int i = 0; i < of.shape.faceCount; ++i) {
        if (!counted(i)) continue;
        const Real s = gap(i);
        if (maximum - s > tie) continue;
        if (!of.shape.faces[i].internal) return {i, s, maximum};
        if (first.face < 0) first = {i, s, maximum};
    }
    return first;
}

// Образуют ли два ребра грань разности Минковского. На единичной сфере ребру A соответствует
// дуга между нормалями его граней a и b, ребру B — дуга между −c и −d; пара даёт грань разности,
// если дуги пересекаются. Признак — знаки четырёх смешанных произведений: c · (b × a), d · (b × a),
// a · (d × c), b · (d × c), где c и d уже со знаком минус (arcSide).
//
// Конец одной дуги, лежащий на большом круге другой, — не пересечение: знак нулевого смешанного
// произведения решает округление, и проверка полушария за ним ошибается. Так вертикальное ребро
// коробки «образовывало грань» с горизонтальным ребром дальней стороны тонкой пластины, и зазор
// выходил больше истинного на её толщину. Ось такой пары совпадает с нормалью грани и ею покрыта.
inline bool formsMinkowskiFace(Real cba, Real dba, Real adc, Real bdc) {
    const Real onArc = Real(1e-10);
    for (Real side : {cba, dba, adc, bdc})
        if (abs(side) < onArc) return false;
    return cba * dba < 0 && adc * bdc < 0 && cba * bdc > 0;
}

// Смешанное произведение для проверки грани разности: (sign · нормаль грани другого тела) · (правая нормаль ребра ×
// левая). Зависит от ребра одного тела и грани другого, а не от пары рёбер: у двух кубов это 2 · 12 · 6 скалярных
// произведений вместо 4 на каждую из 144 пар рёбер — CPU держит их таблицей (ArcSides::table, строки — только рёбер,
// прошедших отсев edgeMayBeat), карта считает на месте.
inline Real arcSide(const TransformedView& of, const HullEdge& edge, Vector3 normal, Real sign) {
    const Vector3 arc = of.normals[edge.right].cross(of.normals[edge.left]);
    return (sign * normal).dot(arc);
}

struct ArcSides {
    const TransformedView* of;
    const TransformedView* other;
    Real sign;
    Real* table; // ребро × грань другого тела (of.edgeCount × other.faceCount чисел); nullptr — считать на месте
    // Отметки рёбер, прошедших отсев (edgesMayBeat): words слов по 64 ребра. nullptr — одно слово самого перебора, и рёбра с
    // номером от 64 не отсеиваются: у карты рёбер меньше 64 (gpu/kernels/Hulls.h), а у CPU крупный многогранник иначе перебирал
    // и заполнял таблицу для всех рёбер сверх 64 (кольцо из 16 частей — 84 ребра у части).
    std::uint64_t* kept = nullptr;
    int words = 0;

    // Строка таблицы ребра edge — до первого at с этим ребром.
    void fill(int edge) const {
        if (table)
            for (int f = 0; f < other->shape.faceCount; ++f) table[edge * other->shape.faceCount + f] = arcSide(*of, of->shape.edges[edge], other->normals[f], sign);
    }
    Real at(int edge, int face) const {
        return table ? table[edge * other->shape.faceCount + face] : arcSide(*of, of->shape.edges[edge], other->normals[face], sign);
    }
};

// Радиус шара с центром в начале осей формы внутри неё: наименьшее расстояние до плоскостей граней; ≤ 0 — начало осей не
// внутри формы, оценки edgeMayBeat нет.
inline Real innerRadius(const HullView& hull) {
    Real r = std::numeric_limits<Real>::infinity();
    for (int f = 0; f < hull.faceCount; ++f) r = std::min(r, hull.faces[f].offset);
    return r;
}

// Достигает ли наибольшее d · n на дуге между единичными n1 и n2 значения bound; a1 = n1 · d, a2 = n2 · d, c = n1 · n2.
// Box3D b3TestEdgeCandidateSorted (src/convex_manifold_wide.inl, MIT; Cairn Overturf, Dirk Gregorius): у крайних точек дуги —
// a1, a2; внутри максимум есть, только если u = min − c · max ≥ 0, и тогда его квадрат (max² (1 − c²) + u²) / (1 − c²).
// Почти совпадающие нормали (1 − c² < 10⁻⁴) — ребро остаётся.
inline bool arcReaches(Real a1, Real a2, Real c, Real bound) {
    const Real hi = std::max(a1, a2), lo = std::min(a1, a2), u = lo - c * hi, s = 1 - c * c;
    return hi >= bound || (u >= 0 && (s < Real(1e-4) || u * u >= (bound - hi) * (bound + hi) * s));
}

// Может ли ось пары с ребром edge тела of дать зазор больше floor. Ось пары лежит на дуге ребра (между нормалями его граней), а
// зазор вдоль n не больше n · (x − p) для любой точки x другого тела (p — точка ребра, опора of вдоль n). Две оценки: центр c с
// радиусом r вписанного шара — n · (c − p) − r (Box3D: inscribed sphere edge test) — и вершина deep, самая глубокая вдоль лучшей оси
// граней: у крупного многогранника вписанный шар мал, и по нему одному проходили почти все рёбра около касания.
inline bool edgeMayBeat(const TransformedView& of, const HullEdge& edge, Vector3 otherCentre, Real otherRadius, Vector3 deep, Real floor) {
    const Vector3 p = of.vertices[edge.tail], n1 = of.normals[edge.left], n2 = of.normals[edge.right], d = otherCentre - p, v = deep - p;
    const Real c = n1.dot(n2);
    return arcReaches(n1.dot(d), n2.dot(d), c, floor + otherRadius) && arcReaches(n1.dot(v), n2.dot(v), c, floor);
}

// Отметки рёбер: бит e % 64 слова e / 64 — ребро e. Слов хватает на все рёбра: у CPU по слову на 64 ребра (ArcTables), у карты
// рёбер меньше 64 (оболочка до kHullVertices = 16 вершин — не больше 42 рёбер).
struct EdgeMask {
    std::uint64_t* bits;
    int words;
    // Первое отмеченное ребро с номером не меньше e; −1 — таких нет.
    int next(int e) const {
        for (int w = e >> 6; w < words; ++w) {
            const std::uint64_t rest = w == e >> 6 ? bits[w] & (~std::uint64_t(0) << (e & 63)) : bits[w];
            if (rest) return 64 * w + __builtin_ctzll(rest);
        }
        return -1;
    }
};

// Рёбра of, прошедшие отсев edgeMayBeat, — в mask; их строки таблицы заполнены.
inline void edgesMayBeat(const TransformedView& of, const TransformedView& other, Real radius, Vector3 deep, const ArcSides& sides, Real floor, EdgeMask mask) {
    for (int w = 0; w < mask.words; ++w) mask.bits[w] = 0;
    for (int e = 0; e < of.shape.edgeCount; ++e)
        if (edgeMayBeat(of, of.shape.edges[e], other.centre, radius, deep, floor)) mask.bits[e >> 6] |= std::uint64_t(1) << (e & 63), sides.fill(e);
}

// Оси пар рёбер: лучше оси best — заменяют её. sidesA — рёбра A против граней B (знак −1), sidesB — наоборот (+1). Зазор больше
// stop — перебор окончен, ответ — ось, которая это показала (тела разделены; её запоминает массовый режим). Рёбра, ось которых не
// может быть лучше best с запасом (edgesMayBeat; у двух кубов в касании остаётся по 2–4 ребра из 12), не перебираются: их зазор
// меньше best и maximum, поэтому ответ и maximum те же, что у полного перебора; запас — 10⁻³ размера пары сверх округления tie.
inline SeparatingAxis bestEdgePair(const TransformedView& A, const TransformedView& B, SeparatingAxis best, Real preference, Real tie, Real& maximum,
                                   const ArcSides& sidesA, const ArcSides& sidesB, Real stop = std::numeric_limits<Real>::infinity()) {
    // Отсев верен, только если начала осей обеих форм внутри них: иначе и знак нормали пары (от центра A) не тот.
    const Real rA = innerRadius(A.shape), rB = innerRadius(B.shape), size = (B.centre - A.centre).length() + A.shape.boundingRadius + B.shape.boundingRadius;
    const Real floor = rA > 0 && rB > 0 ? best.separation - Real(1e-3) * size - tie : -std::numeric_limits<Real>::infinity();
    std::uint64_t ownA = 0, ownB = 0;
    const EdgeMask keptA = sidesA.kept ? EdgeMask{sidesA.kept, sidesA.words} : EdgeMask{&ownA, 1}, keptB = sidesB.kept ? EdgeMask{sidesB.kept, sidesB.words} : EdgeMask{&ownB, 1};
    edgesMayBeat(A, B, rB, B.support(-1 * best.normal), sidesA, floor, keptA), edgesMayBeat(B, A, rA, A.support(best.normal), sidesB, floor, keptB);
    for (int i = keptA.next(0); i >= 0; i = keptA.next(i + 1)) {
        const HullEdge& ea = A.shape.edges[i];
        const Vector3 tailA = A.vertices[ea.tail], directionA = A.vertices[ea.head] - tailA;
        for (int j = keptB.next(0); j >= 0; j = keptB.next(j + 1)) {
            const HullEdge& eb = B.shape.edges[j];
            if (!formsMinkowskiFace(sidesA.at(i, eb.left), sidesA.at(i, eb.right), sidesB.at(j, ea.left), sidesB.at(j, ea.right))) continue;
            const Vector3 tailB = B.vertices[eb.tail], directionB = B.vertices[eb.head] - tailB;
            const Vector3 axis = directionA.cross(directionB);
            const Real axisLength = axis.length();
            // Почти параллельные рёбра оси не задают; такой случай покрыт осями граней.
            if (axisLength <= 64 * kEpsilon * directionA.length() * directionB.length()) continue;
            // Ось направляется наружу тела A — от его центра к ребру.
            const Vector3 normal = (axis.dot(tailA - A.centre) < 0 ? -1 / axisLength : 1 / axisLength) * axis;
            const Real s = normal.dot(tailB - tailA);
            maximum = std::max(maximum, s);
            if (maximum > stop) return {SeparatingAxis::Kind::EdgePair, s, normal, i, j};
            if (s > best.separation + (best.kind == SeparatingAxis::Kind::EdgePair ? tie : preference))
                best = {SeparatingAxis::Kind::EdgePair, s, normal, i, j};
        }
    }
    return best;
}

inline SeparatingAxis bestFaceInA(const TransformedView& A, const TransformedView& B, Real preference, Real tie, Real& maximum) {
    const FaceChoice a = faceAxis(A, B, tie), b = faceAxis(B, A, tie);
    maximum = std::max(a.maximum, b.maximum);
    const bool surfaceB = A.shape.faces[a.face].internal && !B.shape.faces[b.face].internal && b.gap >= a.maximum - tie;
    if (surfaceB || b.gap > a.gap + preference) return {SeparatingAxis::Kind::FaceB, b.gap, -B.normals[b.face], 0, b.face};
    return {SeparatingAxis::Kind::FaceA, a.gap, A.normals[a.face], a.face, 0};
}

// stop — как у bestEdgePair: зазор по граням уже дальше — рёбра не перебираются.
inline SeparatingAxis scanAxes(const TransformedView& A, const TransformedView& B, Real preference, Real& maximum, const ArcSides& sidesA, const ArcSides& sidesB,
                               Real stop = std::numeric_limits<Real>::infinity()) {
    const Real tie = axisRoundoff(A, B);
    const SeparatingAxis face = bestFaceInA(A, B, preference, tie, maximum);
    return maximum > stop ? face : bestEdgePair(A, B, face, preference, tie, maximum, sidesA, sidesB, stop);
}

// Ось наружной грани (ConvexHull::outerFace), если она есть у одного из тел; false — ни у одного.
inline bool outerFaceAxis(const TransformedView& A, const TransformedView& B, SeparatingAxis& axis) {
    if (A.shape.outerFace >= 0) {
        const Vector3 n = A.normals[A.shape.outerFace];
        axis = {SeparatingAxis::Kind::FaceA, n.dot(B.support(-1 * n) - A.pointOnFace(A.shape.outerFace)), n, A.shape.outerFace, 0};
        return true;
    }
    if (B.shape.outerFace >= 0) {
        const Vector3 n = B.normals[B.shape.outerFace];
        axis = {SeparatingAxis::Kind::FaceB, n.dot(A.support(-1 * n) - B.pointOnFace(B.shape.outerFace)), -1 * n, 0, B.shape.outerFace};
        return true;
    }
    return false;
}

} // namespace sat
} // namespace kp
