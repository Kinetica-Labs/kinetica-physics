#include <world/World.h>

#include <collision/PairFinder.h>
#include <math/StepMemory.h>

#include <algorithm>

namespace kp {

// Тихий кадр: наибольший путь точки любого тела за dt при нынешних скоростях не больше soft.contactDrift —
// с таким сдвигом площадка пары и так идёт за телами (ManifoldMemory: допуск recycleDistance не меньше).
bool World::quiet(Real dt) const {
    for (const Body& body : m_bodies)
        if ((!body.isStatic() || isDriven(body)) && (body.linearVelocity().length() + body.angularVelocity().length() * body.boundingRadius()) * dt > soft.contactDrift) return false;
    return true;
}

void World::selectStepMemory() {
    if ((realtime && box3d)==m_boxStep.started()) return;
    m_pairs.clear();
    if (m_boxStep.started()) m_boxStep.clear();
    else {
        m_contactForces.clear(), m_jointImpulses.clear();
        m_manifolds={}, m_candidates={}, m_stopped={};
    }
}

void World::step(Real dt) {
    const StepMemory memory; // рабочие массивы шага — из запаса потока (math/StepMemory.h)
    m_report = {};
    m_sleep.track(m_bodies.size());
    m_sleep.wakeTouched(m_bodies, m_joints, gravity, dt, sleeping);
    const StageObserver watch = observer ? StageObserver([this](StepStage stage) { observer->after(stage, *this); }) : StageObserver();
    selectStepMemory();
    if (realtime && box3d) {
        m_boxStep.runFrame(m_bodies, m_joints, gravity, dt, soft, m_pairs, watch);
        m_report.segments = dt > 0 ? std::max(1,soft.substeps) : 0;
    } else if (realtime) {
        SoftStep part = soft;
        part.observer = watch;
        m_manifolds.tolerance = soft.recycleDistance;
        // В тихом кадре контакты ищутся один раз: четыре поиска нужны при ударах, а в покое не меняют ни
        // осадку, ни перекрытие и стоят трети кадра (замер H69).
        const int updates = (soft.contactUpdates == 1 || quiet(dt)) ? 1 : soft.contactUpdates;
        part.restSpeed = soft.contactDrift / dt; // тело стоит, если его точка не пройдёт за кадр больше допуска
        part.substeps = std::max(1, soft.substeps / updates);
        for (int update = 0; update < updates; ++update) {
            PairFinder finder(m_bodies, gravity);
            finder.boundary = soft.edgeSlop, finder.memory = &m_manifolds, finder.remembered = &m_candidates;
            finder.collect(dt / updates, m_joints, m_pairs);
            notify(watch, StepStage::Pairs);
            part.step(m_bodies, m_pairs, m_joints, gravity, dt / updates, m_contactForces, m_jointImpulses, shockPropagation);
        }
        m_report.segments = part.substeps * updates;
    } else {
        ExactStep exact(m_bodies, m_joints, gravity, m_contactForces, m_stopped, m_report);
        exact.shockPropagation = shockPropagation, exact.maxSegments = maxSegments;
        exact.observer = watch;
        exact.run(dt);
    }
    for (Body& body : m_bodies) body.force = body.torque = {}; // приложенная сила действует один шаг (Body::force)
    if (sleeping) m_sleep.settle(m_bodies, m_joints, gravity, dt, sleepSpeed, sleepTime, realtime ? &m_pairs : nullptr);
    m_report.asleep = m_sleep.count();
}

} // namespace kp
