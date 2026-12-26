#include "world/World.hpp"

#include "WorldSteps.hpp"
#include "dynamics/exact/ExactStep.hpp"
#include "memory/StepMemory.hpp"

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
    const StepMemory memory; // рабочие массивы шага — из запаса потока (memory/StepMemory.hpp)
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
    exact.maxSegments = maxSegments;
    exact.observer = watch;
    exact.run(dt);
    m_steps->contactPairs = std::move(exact.lastPairs);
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
        contactPairs.clear();
        slidingStop = {};
    } else {
        realtime.clear();
    }
}

JointReaction reaction(const World& world, size_t joint) {
    const std::vector<JointReaction>& reactions = world.m_steps->reactions;
    return joint < reactions.size() ? reactions[joint] : JointReaction{};
}

std::vector<PointForce> contactForces(const World& world) {
    const RealtimeStep& realtime = world.m_steps->realtime;
    ContactForces ofRealtime;
    if (realtime.started()) realtime.observe(ofRealtime);
    const ContactForces& forces = realtime.started() ? ofRealtime : world.m_steps->contactForces;

    std::vector<PointForce> result;
    for (const ContactPair& pair : StepObserver::contactPairs(world)) {
        for (const ContactPoint& point : pair.manifold.points) {
            const auto found = forces.find({pair.a, pair.b, point.id, pair.partA, pair.partB});
            if (found == forces.end() || !(found->second.normal > 0)) continue;
            result.push_back({BodyId(pair.a), BodyId(pair.b), pair.partA, pair.partB, point.id,
                              Real(0.5) * (point.onA + point.onB), pair.manifold.normal, found->second.normal,
                              found->second.tangent});
        }
    }
    return result;
}

const std::vector<ContactPair>& StepObserver::contactPairs(const World& world) {
    const World::Steps& steps = *world.m_steps;
    if (!steps.realtime.started()) return steps.contactPairs;
    steps.realtime.observe(steps.observed);
    return steps.observed;
}

const RealtimeStep& StepObserver::realtimeStep(const World& world) { return world.m_steps->realtime; }

} // namespace kp
