#pragma once
// Касание круглого тела — шара, капсулы или цилиндра — с оболочкой и круглых тел между собой: формулами, без общей
// площадки (ContactPatch). Зазор над плоскостью грани не больше расстояния между телами, а если под самой низкой
// точкой круглого тела лежит сама грань, то равен ему, и пара решена. Когда ближайшее место — ребро или вершина
// оболочки, его находит спуск GJK в её осях, начиная с симплекса прошлого кадра.

#include "PatchPoint.hpp"
#include "collision/narrowphase/Gjk.hpp"

namespace kp {

// Что решили формулы: тела не коснутся за кадр (Apart); касаются, нормаль и точки записаны (Touching); формулы не
// решают, нужен общий поиск examineIncidentPair (Unknown) — обе формы оболочки, оболочка скруглена, тела вошли
// друг в друга серединами или торец цилиндра свисает с грани.
enum class TouchResult : unsigned char { Apart, Touching, Unknown };

// Нормаль и точки пишутся в to; previous — касание этой пары в прошлом кадре, simplex — память спуска GJK.
// Призму рельефа передаёт сюда только collideOnFacet: отсев по её плоскостям — там.
TouchResult collideRound(const PlacedPart& a, const PartCore& coreA, const PlacedPart& b, const PartCore& coreB,
                         const Within& within, const Contact* previous, SimplexCache& simplex, Contact& to);

} // namespace kp
