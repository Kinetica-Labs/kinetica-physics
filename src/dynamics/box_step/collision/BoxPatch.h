#pragma once
// Касание двух брусков — короткий путь вместо общего поиска по вершинам и рёбрам оболочек (HullVsHullAlgorithm::incidentPatch). Ось,
// грани, обрезка и номера точек те же; точек сразу не больше четырёх (ReducePatch.h). Опорные вершины бруска известны по знакам
// косинусов между осями, поэтому все 15 осей — это матрица 3 × 3 и три десятка сложений (Gottschalk, Lin, Manocha, SIGGRAPH 1996).

#include "PatchPoint.h"

namespace kp::boxstep {

// Нормаль и точки касания — в to; false — точек нет. before — касание этой пары в прошлом кадре: пока его точки есть среди вершин обрезки,
// выбор четырёх из них прежний.
bool collideBoxes(const PlacedPart& a, const PlacedPart& b, const Within& within, const Contact* before, Contact& to);

} // namespace kp::boxstep
