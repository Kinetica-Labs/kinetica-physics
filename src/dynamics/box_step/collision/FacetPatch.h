#pragma once
// Касание тела с треугольником рельефа (Facet). Сначала отсев: треугольник и три стены под его сторонами — плоскости, и расстояния тела до
// всех четырёх считаются одной пачкой, без перевода его вершин в оси призмы. Близкому многограннику — обрезка обращённой к треугольнику
// грани, круглому телу — формулы RoundPatch.

#include "RoundPatch.h"

namespace kp::boxstep {

// Одно из тел — призма рельефа. boundary — м: точка так близко к краю треугольника — на нём; прочее — как у collideRound.
Meeting collideOnFacet(const PlacedPart& a, const PartCore& coreA, const PlacedPart& b, const PartCore& coreB, const Within& within, Real boundary,
                       const Contact* before, SimplexCache& simplex, Contact& to);

} // namespace kp::boxstep
