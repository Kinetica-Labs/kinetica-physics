#pragma once
// Острова касаний шага M, где опора и трение решаются вместе и точно (ConeSolver), а не проходами пачек. Остров проходит все подшаги
// кадра сам, одним потоком; его касания в пачки не попадают, его тел общий подшаг не трогает. Файл .cpp собран с AVX2, поэтому
// здесь — только вызовы.

#include "ContactConstraint.h"
#include <dynamics/box_step/RestingIslands.h>

#include <memory>

namespace kp::boxstep {

class Islands;

struct ConeIslands {
    virtual ~ConeIslands() = default;
    virtual std::size_t jobs() const = 0;
    // Острова задания: n подшагов подряд. Скорости, сдвиги и повороты тел — в states, импульсы — в касаниях list, вставшие — в resting.
    virtual void solve(std::size_t job, PairList& list, const std::vector<Body>& bodies, StepArray<BodyState>& states, const Step& step,
                       float maxSpin, int n, RestingIslands& resting) = 0;
};

// keys — остров касания (меньшее подвижное тело) или −1, если касание решают пачки.
std::unique_ptr<ConeIslands> makeCones(const PairList& list, const StepArray<int>& keys, std::size_t threads);
// ConePlan.cpp: какие острова решаются точно; ответ — keys, пустой, если таких нет. maxPoints — точек в острове, не больше.
StepArray<int> planCones(const PairList& list, const StepArray<BodyState>& states, const JointSet& joints, const Islands& islands, std::size_t maxPoints);

} // namespace kp::boxstep
