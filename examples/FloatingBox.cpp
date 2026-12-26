// Куб в спокойной воде: сила Архимеда против веса. Поверхность воды — y = 0, вода движению не сопротивляется.
// Поднятый над равновесием куб качается с периодом T = 2π √(осадка / g).

#include "scenes/FloatingBox.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

using namespace kp;
using namespace floating_box;

namespace {

struct Motion {
    Real farthest = 0; // м: наибольшее отклонение от равновесия
    Real period = 0;   // с; ноль — куб не качался
};

// Куб отпускают на lift метров выше равновесия и смотрят две секунды или до конца первого колебания.
Motion observe(Real lift) {
    World world = build(lift);
    Motion motion;
    Real previousOffset = lift;
    Real previousCrossing = -1;

    for (int frame = 0; frame < 960; ++frame) {
        applyBuoyancy(world, frame * double(dt));
        world.step(dt);
        const Real offset = world.body(boxId).position.y - equilibriumY;
        motion.farthest = std::max(motion.farthest, std::abs(offset));

        const bool sinksThroughRest = lift > 0 && previousOffset > 0 && offset <= 0;
        if (sinksThroughRest) {
            const Real crossing = (frame + previousOffset / (previousOffset - offset)) * dt;
            if (previousCrossing >= 0) {
                motion.period = crossing - previousCrossing;
                return motion;
            }
            previousCrossing = crossing;
        }
        previousOffset = offset;
    }
    return motion;
}

bool isNear(Real value, Real expected, Real tolerance) { return std::abs(value - expected) < tolerance; }

} // namespace

int main() {
    const Real weight = boxDensity * edge * edge * edge * gravity;
    const Real inAir = buoyantForce(submergedDepth(edge));
    const Real afloat = buoyantForce(submergedDepth(equilibriumY));
    const Real sunk = buoyantForce(submergedDepth(-edge));
    std::printf("вес куба %.3f Н; вода держит: над водой %.3f, на плаву %.3f, под водой %.3f Н\n", weight, inAir,
                afloat, sunk);

    const Real drift = observe(0).farthest;
    std::printf("осадка %.3f м; в покое куб ушёл на %.3g м\n", draft, drift);

    const Real period = observe(Real(0.01)).period;
    const Real expectedPeriod = 2 * kPi * kp::sqrt(draft / gravity);
    std::printf("период %.5f с, по формуле %.5f с\n", period, expectedPeriod);

    // Куб вдвое легче воды: на плаву он погружён наполовину.
    constexpr Real kForceError = Real(1e-6); // Н
    const bool forcesAgree = inAir == 0 && isNear(afloat, weight, kForceError) && isNear(sunk, 2 * weight, kForceError);
    const bool staysAtRest = drift < Real(1e-6);
    const bool periodAgrees = isNear(period, expectedPeriod, Real(0.01) * expectedPeriod);
    return forcesAgree && staysAtRest && periodAgrees ? 0 : 1;
}
