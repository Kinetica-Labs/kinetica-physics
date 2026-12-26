#pragma once
// Два круглых тела — шар, капсула, цилиндр — между собой. Ось одного — отрезок, ось другого — отрезок или цилиндр:
// по ним находятся ближайшие места и концы общего участка, на которых тела касаются.

#include "PatchPoint.hpp"
#include "RoundVsHullPatch.hpp"

namespace kp {

// Нормаль и точки пишутся в to. Unknown — тела вошли друг в друга глубже скругления или цилиндры касаются торцами
// и кромками: решает общий поиск.
TouchResult collideTwoRounds(const ShapedPart& a, const ShapedPart& b, const Within& within, Contact& to);

} // namespace kp
