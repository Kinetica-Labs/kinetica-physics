#pragma once
// Столбики в островах, которые решают проходы. Проход передаёт силу на одно тело за раз, и высокий столбик для него — гибкий прут: он клонится и
// раскачивается сам. Поэтому касания столбика — один блок: в каждом подшаге, после проходов, они решаются точно и вместе (ConePiece), а касания с
// соседями остаются проходам — блочный метод Гаусса — Зейделя.

#include "ContactConstraint.h"
#include "../threads/ColorPass.h"

#include <memory>

namespace kp::boxstep {

struct Pillars {
    virtual ~Pillars() = default;
    virtual void warm(const ColorPass& round) = 0;     // импульсы прошлого подшага — скоростям тел
    virtual void settle(const ColorPass& round) = 0;   // касания столбиков — при скоростях, которые дали проходы
    virtual void finish(const ColorPass& round) = 0;   // после подшагов: импульсы — в касания
};

// PillarPlan.cpp: по касаниям — столбик (его нижнее тело) или −1; пусто — столбиков нет. exact — касания островов, которые и так решаются точно;
// up — от тяжести вверх; h — подшаг, с.
StepArray<int> planPillars(const PairList& list, const StepArray<BodyState>& states, const StepArray<int>& exact, F3 up, float h, const ColorPass& round);
// n подшагов step.
std::unique_ptr<Pillars> makePillars(PairList& list, const StepArray<int>& keys, const std::vector<Body>& bodies, StepArray<BodyState>& states,
                                     const Step& step, float maxSpin, int n);

} // namespace kp::boxstep
