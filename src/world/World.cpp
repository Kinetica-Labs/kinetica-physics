#include <world/World.h>

#include <collision/PairFinder.h>
#include <math/StepMemory.h>

#include <algorithm>

namespace kp {

// Тихий кадр: наибольший путь точки любого тела за dt при нынешних скоростях не больше soft.contactDrift —
// с таким сдвигом площадка пары и так идёт за телами (ManifoldMemory: допуск recycleDistance не меньше).
bool World::quiet(Real dt) const {
    for (const Body& body : bodies_)
        if ((!body.isStatic() || isDriven(body)) && (body.linearVelocity().length() + body.angularVelocity().length() * body.boundingRadius()) * dt > soft.contactDrift) return false;
    return true;
}

void World::selectStepMemory() {
    if ((realtime && box3d)==boxStep_.started()) return;
    pairs_.clear();
    if (boxStep_.started()) boxStep_.clear();
    else {
        contactForces_.clear(), jointImpulses_.clear();
        manifolds_={}, candidates_={}, stopped_={};
    }
}

void World::step(Real dt) {
    const StepMemory memory; // рабочие массивы шага — из запаса потока (math/StepMemory.h)
    report_ = {};
    sleep_.track(bodies_.size());
    sleep_.wakeTouched(bodies_, joints_, gravity, dt, sleeping);
    const StageObserver watch = observer ? StageObserver([this](StepStage stage) { observer->after(stage, *this); }) : StageObserver();
    selectStepMemory();
    if (realtime && box3d) {
        boxStep_.runFrame(bodies_, joints_, gravity, dt, soft, pairs_, watch);
        report_.segments = dt > 0 ? std::max(1,soft.substeps) : 0;
    } else if (realtime) {
        SoftStep part = soft;
        part.observer = watch;
        manifolds_.tolerance = soft.recycleDistance;
        // В тихом кадре контакты ищутся один раз: четыре поиска нужны при ударах, а в покое не меняют ни
        // осадку, ни перекрытие и стоят трети кадра (замер H69).
        const int updates = (soft.contactUpdates == 1 || quiet(dt)) ? 1 : soft.contactUpdates;
        part.restSpeed = soft.contactDrift / dt; // тело стоит, если его точка не пройдёт за кадр больше допуска
        part.substeps = std::max(1, soft.substeps / updates);
        for (int update = 0; update < updates; ++update) {
            PairFinder finder(bodies_, gravity);
            finder.boundary = soft.edgeSlop, finder.memory = &manifolds_, finder.remembered = &candidates_, finder.band = soft.speculativeDistance;
            finder.substepFraction = Real(1) / part.substeps;
            finder.witnessTime = soft.speculativeDistance > 0 && !soft.coupledFriction ? dt / updates : 0;
            finder.collect(dt / updates, joints_, pairs_);
            notify(watch, StepStage::Pairs);
            part.step(bodies_, pairs_, joints_, gravity, dt / updates, contactForces_, jointImpulses_, shockPropagation);
        }
        report_.segments = part.substeps * updates;
    } else {
        ExactStep exact(bodies_, joints_, gravity, contactForces_, stopped_, report_);
        exact.shockPropagation = shockPropagation, exact.maxSegments = maxSegments;
        exact.observer = watch;
        exact.run(dt);
    }
    for (Body& body : bodies_) body.force = body.torque = {}; // приложенная сила действует один шаг (Body::force)
    if (sleeping) sleep_.settle(bodies_, joints_, gravity, dt, sleepSpeed, sleepTime);
    report_.asleep = sleep_.count();
}

} // namespace kp
