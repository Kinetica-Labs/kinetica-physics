#pragma once
// Касание тела с треугольником рельефа (Facet). Рельеф — неподвижная сетка треугольников, и каждый из них —
// призма: сам треугольник сверху и три стены под его сторонами. Сначала отсев: расстояния тела до этих четырёх
// плоскостей считаются одной пачкой, без перевода вершин тела в оси призмы. Близкому многограннику достаётся
// обрезка его грани, обращённой к треугольнику, круглому телу — формулы RoundVsHullPatch.

#include "RoundVsHullPatch.hpp"

namespace kp {

// Одно из тел — призма рельефа. boundary, м: точка так близко к краю треугольника лежит на нём. Остальное — как
// у collideRound.
TouchResult collideOnFacet(const PlacedPart& a, const PartCore& coreA, const PlacedPart& b, const PartCore& coreB,
                           const Within& within, Real boundary, const Contact* previous, SimplexCache& simplex,
                           Contact& to);

} // namespace kp
