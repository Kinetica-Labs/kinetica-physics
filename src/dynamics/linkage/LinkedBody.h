#pragma once
// Тело цепочки (Linkage) и векторы, на которых считается её система: скорости приходят во float, сама система — в Real.

#include "body/BodyState.h"
#include "body/PoseIntegration.h"

#include <math/StepMemory.h>

namespace kp {

using Real3 = LaneVector<Real>;

inline Real3 widen(Float3 v) { return {Real(v.x), Real(v.y), Real(v.z)}; }

struct LinkedBody {
    int index{};
    BodySolverData* data{};
    Quaternion startPose;            // в начале кадра
    Rotation<float> orientation;     // она же
    Float3 inertia;                  // настоящие главные моменты, кг·м²; в data они бывают подняты (LinkageStretch.h)
    FreeTurn turn;                   // поворот за подшаг при нынешней угловой скорости
    Float3 startVelocity, startSpin; // скорости перед толчком
};

} // namespace kp
