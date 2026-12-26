#include "collision/narrowphase/NarrowPhaseAlgorithm.hpp"

#include "collision/narrowphase/HullVsHullAlgorithm.hpp"
#include "HullVsRoundAlgorithm.hpp"
#include "RoundVsRoundAlgorithm.hpp"

namespace kp {

const NarrowPhaseAlgorithm& NarrowPhaseAlgorithm::between(const ConvexShape& a, const ConvexShape& b) {
    static const HullVsHullAlgorithm hulls;
    static const HullVsRoundAlgorithm mixed;
    static const RoundVsRoundAlgorithm rounds;
    const int hullCount = (a.hull() != nullptr) + (b.hull() != nullptr);
    if (hullCount == 2) return hulls;
    if (hullCount == 1) return mixed;
    return rounds;
}

} // namespace kp
