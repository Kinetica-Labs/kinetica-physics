#pragma once
// Ускорение Андерсона для повторения z ← G(z) (D. G. Anderson, J. ACM
// 12, 1965; H. F. Walker, P. Ni, SIAM J. Numer. Anal. 49, 2011).

#include "memory/StepMemory.hpp"
#include "math/math_functions.hpp"

#include <utility>

namespace kp {

// Следующее приближение — сочетание последних: то, у которого невязка G(z) − z, предсказанная по
// прежним, наименьшая. Там, где простое повторение ходит кругами или сходится в разы за круг, оно
// находит неподвижную точку линейной G за столько кругов, сколько у неё направлений.
class AndersonMixing {
public:
    // weight — цена единицы каждой составляющей z в норме невязки.
    explicit AndersonMixing(StepArray<Real> weight) : m_weight(std::move(weight)) {}

    // point — z, image — G(z); ответ — следующее z.
    StepArray<Real> next(const StepArray<Real>& point, StepArray<Real> image);

private:
    // Чем круг отличается от предыдущего
    struct Change {
        StepArray<Real> residual, image;
    };

    StepArray<Real> m_weight;
    StepArray<Change> m_changes; // от старых к новым
    Change m_last;
};

} // namespace kp
