#pragma once
// Теорема о разделяющей оси для двух выпуклых многогранников на простых данных (HullView): одна реализация для CPU
// (Sat.cpp) и видеокарты (gpu/) — устройство и источники в шапке Sat.h. Многогранник уже перенесён в общие оси
// (TransformedView); массивы вершин и нормалей даёт вызывающий: CPU — по размеру тела, карта — постоянной ёмкости.

#include <collision/shapes/HullView.h>
#include <math/Transform.h>

#include <algorithm>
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
    int best = 0;
    Real maximum = gap(0), runnerUp = -std::numeric_limits<Real>::infinity();
    for (int i = 1; i < of.shape.faceCount; ++i) {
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
// произведений вместо 4 на каждую из 144 пар рёбер — CPU держит их таблицей (ArcSides::table), карта считает на месте.
inline Real arcSide(const TransformedView& of, const HullEdge& edge, Vector3 normal, Real sign) {
    const Vector3 arc = of.normals[edge.right].cross(of.normals[edge.left]);
    return (sign * normal).dot(arc);
}

struct ArcSides {
    const TransformedView* of;
    const TransformedView* other;
    Real sign;
    const Real* table; // ребро × грань другого тела; nullptr — считать на месте

    Real at(int edge, int face) const {
        return table ? table[edge * other->shape.faceCount + face] : arcSide(*of, of->shape.edges[edge], other->normals[face], sign);
    }
};

// Таблица ArcSides в массив вызывающего: of.edgeCount × other.faceCount чисел.
inline void fillArcSides(const TransformedView& of, const TransformedView& other, Real sign, Real* out) {
    for (int e = 0; e < of.shape.edgeCount; ++e)
        for (int f = 0; f < other.shape.faceCount; ++f) out[e * other.shape.faceCount + f] = arcSide(of, of.shape.edges[e], other.normals[f], sign);
}

// Оси пар рёбер: лучше оси best — заменяют её. sidesA — рёбра A против граней B (знак −1), sidesB — наоборот (+1).
inline SeparatingAxis bestEdgePair(const TransformedView& A, const TransformedView& B, SeparatingAxis best, Real preference, Real tie, Real& maximum,
                                   const ArcSides& sidesA, const ArcSides& sidesB) {
    for (int i = 0; i < A.shape.edgeCount; ++i) {
        const HullEdge& ea = A.shape.edges[i];
        const Vector3 tailA = A.vertices[ea.tail], directionA = A.vertices[ea.head] - tailA;
        for (int j = 0; j < B.shape.edgeCount; ++j) {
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

inline SeparatingAxis scanAxes(const TransformedView& A, const TransformedView& B, Real preference, Real& maximum, const ArcSides& sidesA, const ArcSides& sidesB) {
    const Real tie = axisRoundoff(A, B);
    const SeparatingAxis face = bestFaceInA(A, B, preference, tie, maximum);
    return bestEdgePair(A, B, face, preference, tie, maximum, sidesA, sidesB);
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
