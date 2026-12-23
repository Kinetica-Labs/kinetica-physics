#pragma once
// Расстояние между двумя выпуклыми формами: алгоритм Гилберта — Джонсона — Кёрти.
//
// Разность Минковского A − B = {a − b} выпукла, а расстояние между A и B равно расстоянию от
// начала координат до неё. Алгоритм строит внутри разности симплекс (точку, отрезок,
// треугольник, тетраэдр) из опорных точек и каждый раз сдвигает его к началу координат.
// Симплекс живёт в пространстве разности: это не тетраэдр поверхности тела. Из него берутся
// веса, по которым восстанавливаются ближайшие точки на самих телах.
//
// Gilbert, Johnson, Keerthi, «A fast procedure for computing the distance between complex
// objects in three-dimensional space», IEEE J. Robotics and Automation 4(2), 1988.

#include <limits>
#include <collision/narrowphase/GjkCore.h>
#include <collision/shapes/ConvexShape.h>
#include <math/Transform.h>

namespace kp {

// farther — предел, дальше которого расстояние вызывающему не нужно: поиск пар отвергает девять пар
// частей из десяти именно так, а доказать «дальше предела» можно за шаг-два спуска вместо пяти-шести. cache — симплекс прошлого кадра
// этой пары, если он есть: спуск начинается с него, и нынешний остаётся в нём.
ClosestPoints closestPoints(const ConvexShape& a, const Transform& poseA, const ConvexShape& b, const Transform& poseB,
                            Real farther = std::numeric_limits<Real>::infinity(), SimplexCache* cache = nullptr);

} // namespace kp
