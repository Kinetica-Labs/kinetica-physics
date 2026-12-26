#pragma once
// Тело цепочки (Linkage). Скорости приходят во float, а сама система считается в Real.

#include "body/BodyState.hpp"
#include "body/PoseIntegration.hpp"

#include "memory/StepMemory.hpp"

namespace kp {

struct LinkedBody {
    int index{};
    BodySolverData* data{};
    Quaternion startPose;            // в начале кадра
    Rotation<float> orientation;     // она же
    Float3 inertia;                  // настоящие главные моменты, кг·м²; в data они бывают подняты (LinkageStretch.hpp)
    FreeTurn turn;                   // поворот за подшаг при нынешней угловой скорости
    Float3 startVelocity, startSpin; // скорости перед толчком
};

} // namespace kp
