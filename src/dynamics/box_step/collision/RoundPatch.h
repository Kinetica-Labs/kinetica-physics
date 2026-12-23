#pragma once
// Касание шара, капсулы или цилиндра с гранью оболочки и шаров с капсулами между собой — формулами, без спуска GJK и общей площадки
// (ContactPatch). Зазор над плоскостью грани не больше расстояния между телами; если под самой низкой точкой круглого тела — сама грань, он
// ему равен, и пара решена. Место на ребре или вершине оболочки находит спуск GJK в её осях, с симплекса прошлого кадра.

#include "PatchPoint.h"
#include <collision/narrowphase/GjkCore.h>

namespace kp::boxstep {

// unknown — обе формы — оболочки, тела вошли друг в друга серединами или торец цилиндра свисает с грани: решает общий поиск
// (examineIncidentPair).
enum class Meeting : unsigned char { apart, touching, unknown };
// Нормаль и точки — в to; before — касание этой пары в прошлом кадре, simplex — её память. С призмой рельефа — только через collideOnFacet:
// отсев по её плоскостям — там.
Meeting collideRound(const PlacedPart& a, const PartCore& coreA, const PlacedPart& b, const PartCore& coreB, const Within& within, const Contact* before,
                     SimplexCache& simplex, Contact& to);

} // namespace kp::boxstep
