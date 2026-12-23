#pragma once
// Конец кадра шага M: путь быстрых тел проверяется на удар (непрерывное столкновение), затем поза и скорость решателя — в Body.

#include "solver/ContactConstraint.h"
#include <dynamics/box_step/ShapePairs.h>

namespace kp::boxstep {

struct FrameEnd {
    const PairList& list;
    const JointSet& joints;
    const ShapePairSearch& geometry;
    StepArray<BodyState>& states;
    std::vector<Body>& bodies;
    F3 gravityDt; // прибавка скорости от тяжести за кадр, м/с

    void run() const;

private:
    using Obstacle = ShapePairSearch::Obstacle;
    StepArray<Real> fractions(const StepArray<int>& swept, const StepArray<unsigned char>& fast, const StepArray<Obstacle>& kind) const;
    struct Links { // место 2c + k — конец k касания c (за касаниями идут сочленения): first — первое место тела, next — следующее за каждым
        StepArray<int> first, next;
    };
    Links fastLinks(const StepArray<unsigned char>& fast) const;
    Real reach(const Contact& contact, int stopped, Real at) const;
    void stopNeighbours(StepArray<Real>& fraction, const StepArray<unsigned char>& fast) const;
};

} // namespace kp::boxstep
