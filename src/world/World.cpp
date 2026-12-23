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
    const bool boxed = realtime && box3d; // у шага M сон свой (RestingIslands)
    m_sleep.wakeTouched(m_bodies, m_joints, gravity, dt, sleeping && !boxed);
    const StageObserver watch = observer ? StageObserver([this](StepStage stage) { observer->after(stage, *this); }) : StageObserver();
    selectStepMemory();
    if (boxed) {
        m_boxStep.run(m_bodies, m_joints, gravity, dt, soft, sleeping ? SleepRule{sleepSpeed, sleepTime} : SleepRule{}, watch);
        m_report.segments = dt > 0 ? std::max(1,soft.substeps) : 0;
    } else if (realtime) {
        SoftStep part = soft;
        part.observer = watch;
        m_manifolds.tolerance = soft.recycleDistance;
        // Обновлений контактов — наибольший делитель числа подшагов, не больше contactUpdates; в тихом кадре — одно: в покое
        // поиск не меняет ни осадки, ни перекрытия и стоит трети кадра (замер H69).
        const int substeps = std::max(1, soft.substeps);
        int updates = (soft.contactUpdates <= 1 || quiet(dt)) ? 1 : std::min(soft.contactUpdates, substeps);
        while (substeps % updates != 0) --updates;
        part.restSpeed = soft.contactDrift / dt; // тело стоит, если его точка не пройдёт за кадр больше допуска
        part.substeps = substeps / updates;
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
    collectReactions(dt);
    for (Body& body : m_bodies) body.force = body.torque = {}; // приложенная сила действует один шаг (Body::force)
    if (sleeping && !boxed) m_sleep.settle(m_bodies, m_joints, gravity, dt, sleepSpeed, sleepTime, realtime ? &m_pairs : nullptr);
    m_report.asleep = m_sleep.count() + m_boxStep.m_resting.asleep();
}

// Реакции сочленений за шаг: M считает их сам (BoxStep), K — здесь, по импульсам связей последнего подшага; точный шаг их
// не считает.
void World::collectReactions(Real dt) {
    const bool fromRows = realtime && !box3d;
    if (realtime && box3d) m_reactions = m_boxStep.m_reactions;
    m_reactions.resize(m_joints.size());
    static thread_local std::vector<Bond> rows;
    for (size_t j = 0; j < m_joints.size(); ++j) {
        JointReaction& reaction = m_reactions[j];
        if (fromRows && j < m_jointImpulses.size()) {
            m_joints[j].writeBonds(m_bodies, m_bodies, rows);
            reaction = rowReaction(rows, m_jointImpulses[j], std::max(1, soft.substeps));
        } else if (!(realtime && box3d)) {
            reaction = {};
        }
        reaction.known = reaction.known && dt > 0;
        addDrive(m_joints[j], m_bodies, dt, reaction);
        reaction.point = m_bodies[size_t(m_joints[j].a)].position, reaction.duration = dt;
    }
}

} // namespace kp
