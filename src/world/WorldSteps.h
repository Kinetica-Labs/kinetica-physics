#pragma once
// Шаги мира и то, что они помнят между кадрами: касания, силы, спящие острова. Из World.h этого не видно —
// программе, которая пользуется миром, оно не нужно.

#include <collision/ContactPair.h>
#include <dynamics/ContactForces.h>
#include "dynamics/exact/ContactSolver.h"
#include "dynamics/realtime/RealtimeStep.h"
#include <joints/JointReaction.h>
#include "IslandSleep.h"
#include <world/World.h>

#include <vector>

namespace kp {

struct World::Steps {
    // Основной шаг помнит всё сам, в том числе спящие острова.
    RealtimeStep realtime;

    // Точный шаг начинает с сил, которыми кончился прошлый кадр.
    ContactForces contactForces;
    ContactSolver::SlidingStop slidingStop; // пара, остановкой скольжения которой кончился прошлый точный шаг
    IslandSleep sleep;

    std::vector<JointReaction> reactions;      // сочленений за последний шаг
    mutable std::vector<ContactPair> observed; // касания основного шага — парами, для приборов

    // Шаг, на который перешли, начинает без чужой памяти: она относится к старым позам.
    void forgetOtherMethod(StepMethod method);
};

} // namespace kp
