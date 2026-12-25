#include <world/World.h>

#include "WorldSteps.h"
#include "dynamics/exact/ExactStep.h"
#include <math/StepMemory.h>

#include <algorithm>

namespace kp {

World::World() : m_steps(Indirect<Steps>::make()) {}

BodyId World::addBody(const Body& body) {
    m_bodies.push_back(body);
    return BodyId(int(m_bodies.size()) - 1);
}

bool World::asleep(BodyId id) const {
    return m_steps->sleep.asleep(size_t(id)) || m_steps->realtime.resting().asleep(size_t(id));
}

void World::wake(BodyId id) {
    m_steps->sleep.wake(m_bodies, size_t(id));
    m_steps->realtime.resting().wake(size_t(id));
}

const MassProperties& World::mass(BodyId id) const {
    return m_steps->sleep.asleep(size_t(id)) ? m_steps->sleep.mass(size_t(id)) : body(id).mass;
}

void World::step(Real dt) {
    const StepMemory memory; // рабочие массивы шага — из запаса потока (math/StepMemory.h)
    const StageObserver watch = observer ? StageObserver([this](StepStage stage) { observer->after(stage, *this); })
                                         : StageObserver();
    const bool ownSleep = method == StepMethod::Realtime; // основной шаг усыпляет острова сам (RestingIslands)
    IslandSleep& sleep = m_steps->sleep;
    m_report = {};
    for (size_t j = 0; j < m_joints.size(); ++j) m_joints[j].prepareStep(m_bodies, dt);
    sleep.track(m_bodies.size());
    sleep.wakeTouched(m_bodies, m_joints, gravity, dt, sleeping && !ownSleep);
    m_steps->forgetOtherMethod(method);

    switch (method) {
    case StepMethod::Exact:
        stepExact(dt, watch);
        break;
    case StepMethod::Realtime:
        stepRealtime(dt, watch);
        break;
    }

    collectReactions(dt);
    for (Body& body : m_bodies) body.force = body.torque = {}; // приложенная сила действует один шаг (Body::force)
    if (sleeping && !ownSleep)
        sleep.settle(m_bodies, m_joints, gravity, dt, sleepSpeed, sleepTime);
    m_report.asleep = sleep.count() + m_steps->realtime.resting().asleepCount();
}

void World::stepExact(Real dt, const StageObserver& watch) {
    ExactStep exact(m_bodies, m_joints, gravity, m_steps->contactForces, m_steps->slidingStop, m_report);
    exact.shockPropagation = shockPropagation;
    exact.maxSegments = maxSegments;
    exact.observer = watch;
    exact.run(dt);
}

void World::stepRealtime(Real dt, const StageObserver& watch) {
    const SleepRule rule = sleeping ? SleepRule{sleepSpeed, sleepTime} : SleepRule{};
    m_steps->realtime.run(m_bodies, m_joints, gravity, dt, settings, rule, watch);
    m_report.segments = dt > 0 ? std::max(1, settings.substeps) : 0;
}

// Основной шаг считает реакции сам. Точный знает только привод.
void World::collectReactions(Real dt) {
    std::vector<JointReaction>& reactions = m_steps->reactions;
    if (method == StepMethod::Realtime) reactions = m_steps->realtime.reactions();
    else reactions.clear();
    reactions.resize(m_joints.size());

    for (size_t j = 0; j < m_joints.size(); ++j) {
        JointReaction& reaction = reactions[j];
        reaction.known = reaction.known && dt > 0;
        addDrive(m_joints[j], m_bodies, dt, reaction);
        reaction.point = m_bodies[m_joints[j].a].position;
        reaction.duration = dt;
    }
}

void World::Steps::forgetOtherMethod(StepMethod method) {
    const bool useRealtime = method == StepMethod::Realtime;
    if (useRealtime == realtime.started()) return;

    if (useRealtime) {
        contactForces.clear();
        slidingStop = {};
    } else {
        realtime.clear();
    }
}

JointReaction reaction(const World& world, size_t joint) {
    const std::vector<JointReaction>& reactions = world.m_steps->reactions;
    return joint < reactions.size() ? reactions[joint] : JointReaction{};
}

const std::vector<ContactPair>& StepObserver::contactPairs(const World& world) {
    const World::Steps& steps = *world.m_steps;
    if (!steps.realtime.started()) {
        static const std::vector<ContactPair> none;
        return none;
    }
    steps.realtime.observe(steps.observed);
    return steps.observed;
}

const RealtimeStep& StepObserver::realtimeStep(const World& world) { return world.m_steps->realtime; }

} // namespace kp
