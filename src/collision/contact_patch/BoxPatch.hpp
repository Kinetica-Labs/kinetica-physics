#pragma once
// Касание двух брусков: короткий путь вместо общего поиска по вершинам и рёбрам оболочек
// (HullVsHullAlgorithm::incidentPatch). Ось разделения, грани, обрезка и номера точек те же, но точек сразу не
// больше четырёх (ReducePatch.hpp). Опорные вершины бруска известны по знакам косинусов между осями, поэтому все
// 15 осей разделения — это матрица 3 × 3 и три десятка сложений (Gottschalk, Lin, Manocha, SIGGRAPH 1996).

#include "PatchPoint.hpp"

namespace kp {

// Записывает в to нормаль и точки касания брусков a и b; false — касания нет. previous — касание этой пары
// в прошлом кадре: пока его точки есть среди вершин обрезки, из них выбираются те же четыре.
bool collideBoxes(const PlacedPart& a, const PlacedPart& b, const Within& within, const Contact* previous, Contact& to);

} // namespace kp
