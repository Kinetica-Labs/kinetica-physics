#pragma once
// Шар, капсула и цилиндр между собой. Ось одного — отрезок, другое — отрезок или цилиндр; ближайшие места и концы общего участка.

#include "PatchPoint.h"
#include "RoundPatch.h"

namespace kp::boxstep {

// unknown — тела вошли друг в друга глубже скругления или цилиндры касаются торцами и кромками.
Meeting collideRounds(const PlacedPart& a, const PartCore& coreA, const PlacedPart& b, const PartCore& coreB, const Within& within, Contact& to);

} // namespace kp::boxstep
