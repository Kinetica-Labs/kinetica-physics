#pragma once
// Поиск цепочек, которые решаются целиком (Linkage).

#include "PointLockRow.hpp"

#include "joints/JointSet.hpp"

namespace kp {

// Разбивает сочленения rows на цепочки; те, чьи тела чего-то касаются или держатся сочленением другого вида, ни в одну
// не входят.
StepArray<StepArray<int>> findLinkages(const StepArray<PointLockRow>& rows, const JointSet& joints,
                                       const StepArray<BodySolverData>& data);

} // namespace kp
