#pragma once
// Шаги мира и то, что они помнят между кадрами: касания, силы, спящие острова. Из World.hpp этого не видно —
// программе, которая пользуется миром, оно не нужно.

#include "collision/ContactPair.hpp"
#include "dynamics/ContactForces.hpp"
#include "dynamics/exact/ContactSolver.hpp"
#include "dynamics/realtime/RealtimeStep.hpp"
#include "joints/JointReaction.hpp"
#include "IslandSleep.hpp"
#include "SensorTracker.hpp"
#include "TouchTracker.hpp"
#include "world/World.hpp"

#include <vector>

namespace kp {

struct World::Steps {
    // Основной шаг помнит всё сам, в том числе спящие острова.
    RealtimeStep realtime;

    // Точный шаг начинает с сил, которыми кончился прошлый кадр.
    ContactForces contactForces;
    std::vector<ContactPair> contactPairs; // к точкам этих пар они приложены
    template<class Visit> void forEachPoint(const Visit& visit) const; // visit(TouchingPoint)
    ContactSolver::SlidingStop slidingStop; // пара, остановкой скольжения которой кончился прошлый точный шаг
    IslandSleep sleep;

    TouchTracker touches;  // для слушателя событий
    SensorTracker sensors; // тоже для него

    std::vector<JointReaction> reactions;      // сочленений за последний шаг
    mutable std::vector<ContactPair> observed; // касания основного шага — парами, для приборов


    // Шаг, на который перешли, начинает без чужой памяти: она относится к старым позам.
    void forgetOtherMethod(StepMethod method, std::vector<Body>& bodies);
    // Тело или сочленение уходит из мира. Новое на том же месте не должно унаследовать его сил, а соседи — спать
    // дальше, будто опора цела.
    void forgetBody(std::vector<Body>& bodies, int body);
    void forgetJoint(std::vector<Body>& bodies, const Joint& joint, size_t index);
};

} // namespace kp
