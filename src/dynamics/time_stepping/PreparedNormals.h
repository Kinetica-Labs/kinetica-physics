#pragma once

#include <dynamics/time_stepping/SoftContact.h>

namespace kp {

// Нормаль и якобиан фиксированы между обновлениями геометрии. Импульсы живут
// в SoftContact вместе с трением и переходят в обычную память сил в конце шага.
class PreparedNormals {
public:
    PreparedNormals(StepArray<SoftContact>& contacts, const StepArray<SolverBody>& states);
    void solve(StepArray<SolverBody>& states, Real h, Real pushSpeed, bool withBias);
    void follow(const StepArray<SolverBody>& states);

private:
    struct Row {
        Vector3 armA, armB, spinA, spinB;
        Real mass;
    };
    StepArray<SoftContact>& contacts_;
    StepArray<Row> rows_;
};

} // namespace kp
