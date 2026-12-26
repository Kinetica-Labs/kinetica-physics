#pragma once
// Теорема о разделяющей оси для двух выпуклых многогранников.
//
// Многогранники не пересекаются тогда и только тогда, когда их проекции на какую-то ось не перекрываются. Искать её
// достаточно среди нормалей граней и векторных произведений пар рёбер, поэтому перебор конечен и ответ точен. Если
// разделяющей оси нет, находится ось наименьшего перекрытия: по ней тела раздвигаются меньше всего.
//
// Из пар рёбер нужны только те, что образуют грань разности Минковского: Gregorius, «The Separating Axis Test between
// Convex Polyhedra», Game Developers Conference, 2013.

#include "TransformedHull.hpp"
#include "math/Transform.hpp"

#include <limits>

namespace kp {

struct SeparatingAxisCache;

// Лучшая ось двух тел в мире.
SeparatingAxis findSeparatingAxis(const ConvexHull& a, const Transform& poseA, const ConvexHull& b,
                                  const Transform& poseB);

// Что нашёл перебор осей пары.
struct AxisScan {
    SeparatingAxis best;
    SeparatingAxis face; // лучшая среди осей граней
    Real largestGap;     // наибольший зазор по всем осям, без предпочтения граней: больше запаса — касания нет
};

// Перебор всех осей; тела даны в общих осях. preference, м: насколько ось пары рёбер или грани B обязана быть лучше оси
// грани A. distance — расстояние между телами, если оно известно (у вошедших друг в друга — ноль): зазор ни одной оси не
// больше него, и пары рёбер, которым не победить, не перебираются.
AxisScan scanAxes(const TransformedView& A, const TransformedView& B, Real preference,
                  Real distance = std::numeric_limits<Real>::infinity());

// Лучшая ось пары рёбер с зазором больше floor; нет такой — face. Зазор больше margin разделяет тела, и перебор кончается
// на нём. prior — ось прошлого кадра: с неё он начинается.
SeparatingAxis findEdgeAbove(const TransformedView& A, const TransformedView& B, SeparatingAxis face, Real floor,
                             Real margin, const SeparatingAxisCache* prior = nullptr);

} // namespace kp
