#pragma once
// Опорные точки ядер форм — общие для классов форм (ConvexHull, Capsule, Cylinder, Sphere) и видеокарты (gpu/):
// одна арифметика, поэтому ответ карты совпадает с CPU бит в бит. ShapeData — форма простыми данными, без
// указателей и виртуальных функций: такую можно держать массивом в памяти карты.

#include <math/Vector3.h>
#include <math/math_functions.h>

namespace kp {

// Многогранник: вершина с наибольшей проекцией на d, при равенстве — первая.
inline Vector3 hullSupport(const Vector3* vertices, int count, Vector3 d) {
    int best = 0;
    Real most = vertices[0].dot(d);
    for (int i = 1; i < count; ++i) {
        const Real projection = vertices[i].dot(d);
        if (projection > most) best = i, most = projection;
    }
    return vertices[best];
}

// Отрезок вдоль оси Y (ядро капсулы): конец в сторону d.
inline Vector3 segmentSupport(Real halfLength, Vector3 d) { return {0, d.y < 0 ? -halfLength : halfLength, 0}; }

// Цилиндр вдоль оси Y: точка окружности торца в сторону d.
inline Vector3 cylinderSupport(Real coreRadius, Real coreHalfHeight, Vector3 d) {
    const Real y = d.y < 0 ? -coreHalfHeight : coreHalfHeight;
    const Real planar = sqrt(d.x * d.x + d.z * d.z);
    if (planar == 0) return {0, y, 0};
    return {coreRadius * d.x / planar, y, coreRadius * d.z / planar};
}

enum class ShapeKind : int { Point, Segment, Cylinder, Hull };

// Форма простыми данными. halfLength — половина отрезка или высоты ядра цилиндра; boundingRadius — радиус
// охватывающего шара (ConvexShape::boundingRadius); вершины многогранника лежат в массиве с номера firstVertex.
struct ShapeData {
    ShapeKind kind = ShapeKind::Point;
    Real radius = 0, halfLength = 0, coreRadius = 0, boundingRadius = 0;
    int firstVertex = 0, vertexCount = 0;
};

// Самое острое ребро, какое бывает у цилиндра: радиус скругления кромки не меньше этого. Острая
// кромка — фигура с ядром во весь цилиндр: ядро перекрывается с другим телом при первом же касании,
// и расстояние между телами приходится считать для цилиндра с кромкой, скруглённой «по глубине», а
// его нижнюю оценку — для острого. У кромки они расходились на 26 мкм при допуске перекрытия
// 10 мкм, и поиск начала перекрытия шёл микросекундными шагами: шаг считался до 72 с. С одним
// постоянным скруглением, большим двух допусков, фигура одна во всех расчётах. Цена — кромка
// «острого» цилиндра скруглена на три сотых миллиметра.
constexpr Real kSharpestEdge = Real(3.2e-5); // м

// Цилиндр вдоль оси Y с половиной высоты halfHeight, радиусом radius и скруглением рёбер rounding: ядро меньше на
// скругление и по радиусу, и по высоте. У цилиндра мельче самого скругления оно занимает не больше четверти
// меньшего размера. Так строит цилиндр и класс Cylinder.
inline ShapeData cylinderData(Real halfHeight, Real radius, Real rounding) {
    const Real least = kSharpestEdge < (halfHeight < radius ? halfHeight : radius) / 4 ? kSharpestEdge : (halfHeight < radius ? halfHeight : radius) / 4;
    ShapeData data;
    data.kind = ShapeKind::Cylinder, data.radius = rounding > least ? rounding : least;
    data.halfLength = halfHeight - data.radius, data.coreRadius = radius - data.radius;
    data.boundingRadius = sqrt(data.coreRadius * data.coreRadius + data.halfLength * data.halfLength) + data.radius;
    return data;
}

inline Vector3 supportOf(const ShapeData& shape, const Vector3* vertices, Vector3 d) {
    switch (shape.kind) {
    case ShapeKind::Segment: return segmentSupport(shape.halfLength, d);
    case ShapeKind::Cylinder: return cylinderSupport(shape.coreRadius, shape.halfLength, d);
    case ShapeKind::Hull: return hullSupport(vertices + shape.firstVertex, shape.vertexCount, d);
    default: return {};
    }
}

// Ядро состоит только из начала осей. Нулевые экстремумы вдоль трёх осей отличают точку от короткого отрезка даже
// при округлении boundingRadius до radius.
inline bool hasPointCore(const ShapeData& shape, const Vector3* vertices) {
    if (shape.boundingRadius != shape.radius) return false;
    const auto at = [&](Vector3 d) { return supportOf(shape, vertices, d); };
    return at({1, 0, 0}).x == 0 && at({-1, 0, 0}).x == 0 && at({0, 1, 0}).y == 0 && at({0, -1, 0}).y == 0 && at({0, 0, 1}).z == 0 &&
           at({0, 0, -1}).z == 0;
}

} // namespace kp
