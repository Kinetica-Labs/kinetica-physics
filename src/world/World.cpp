#include "world/World.hpp"

#include "WorldSteps.hpp"
#include "dynamics/exact/ExactStep.hpp"
#include "memory/StepMemory.hpp"

#include <algorithm>

namespace kp {

World::World() : m_steps(Indirect<Steps>::make()) {}

BodyId World::addBody(const Body& body) {
    if (m_freePlaces.empty()) {
        m_bodies.push_back(body);
        m_generations.push_back(0);
        return BodyId(int(m_bodies.size()) - 1);
    }
    const int place = m_freePlaces.back();
    m_freePlaces.pop_back();
    m_bodies[size_t(place)] = body;
    ++m_generations[size_t(place)];
    return idAt(place);
}

bool World::removeBody(BodyId id) {
    if (!contains(id)) return false;
    const int place = int(id);
    for (size_t j = m_joints.size(); j-- > 0;)
        if (m_joints[j].a == place || m_joints[j].b == place) removeJoint(m_joints[j]);

    m_steps->forgetBody(m_bodies, place);
    m_bodies[size_t(place)] = Body{};
    ++m_generations[size_t(place)];
    m_freePlaces.push_back(place);
    return true;
}

bool World::removeJoint(const Joint& joint) {
    for (size_t j = 0; j < m_joints.size(); ++j) {
        if (&m_joints[j] != &joint) continue;
        m_steps->forgetJoint(m_bodies, joint, j);
        m_joints.remove(j);
        return true;
    }
    return false;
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
    const bool isHeard = dt > 0 && listener;
    if (isHeard) m_steps->touches.startStep(*this);
    else if (dt > 0) m_steps->touches = {}, m_steps->sensors = {};
    advance(dt);
    if (isHeard) reportTouches(dt);
}

template<class Visit> void World::Steps::forEachPoint(const Visit& visit) const {
    for (const ContactPair& pair : contactPairs)
        for (const ContactPoint& point : pair.manifold.points) {
            const auto force = contactForces.find(idOf(pair, point));
            visit(TouchingPoint{pair.a, pair.b, Real(0.5) * (point.onA + point.onB), pair.manifold.normal,
                                point.separation, force != contactForces.end() && force->second.normal > 0});
        }
}

// Слушатель вправе менять мир, поэтому события сначала собраны все.
void World::reportTouches(Real dt) {
    TouchTracker& touches = m_steps->touches;
    const auto see = [&](const TouchingPoint& point) { touches.addPoint(point, *this, dt); };
    if (m_steps->realtime.started()) m_steps->realtime.forEachPoint(see);
    else m_steps->forEachPoint(see);

    const TouchTracker::Changes changes = touches.finishStep(*this);
    const SensorTracker::Changes visits = m_steps->sensors.finishStep(*this);
    EventListener& told = *listener; // слушатель может сам от мира отключиться
    for (const Touch& touch : changes.ended) told.onTouchEnd(*this, touch.a, touch.b);
    for (const Touch& touch : changes.began) told.onTouchBegin(*this, touch);
    for (const auto& [sensor, visitor] : visits.left) told.onSensorLeave(*this, sensor, visitor);
    for (const auto& [sensor, visitor] : visits.entered) told.onSensorEnter(*this, sensor, visitor);
}

void World::advance(Real dt) {
    const StepMemory memory; // рабочие массивы шага — из запаса потока (memory/StepMemory.hpp)
    m_report = {};
    for (size_t j = 0; j < m_joints.size(); ++j) m_joints[j].prepareStep(m_bodies, dt);
    m_steps->forgetOtherMethod(method, m_bodies);

    if (method == StepMethod::Exact) stepExact(dt);
    else stepRealtime(dt);

    collectReactions(dt);
    for (Body& body : m_bodies) body.force = body.torque = {}; // приложенная сила действует один шаг
    fallAsleep(dt);
}

// Точный шаг: от удара до удара.
void World::stepExact(Real dt) {
    m_steps->sleep.track(m_bodies.size());
    m_steps->sleep.wakeTouched(m_bodies, m_joints, gravity, dt, sleeping);

    ExactStep exact(m_bodies, m_joints, gravity, m_steps->contactForces, m_steps->slidingStop, m_report);
    exact.maxSegments = maxSegments;
    exact.observer = stageObserver();
    if (listener)
        exact.onStrike = [this](const auto&... strike) { m_steps->touches.addStrikes(strike...); };
    exact.run(dt);
    m_steps->contactPairs = std::move(exact.lastPairs);
}

// Основной шаг: равные подшаги. Острова он усыпляет и будит сам (RestingIslands).
void World::stepRealtime(Real dt) {
    const SleepRule rule = sleeping ? SleepRule{sleepSpeed, sleepTime} : SleepRule{};
    m_steps->realtime.run(m_bodies, m_joints, gravity, dt, settings, rule, stageObserver());
    m_report.segments = dt > 0 ? std::max(1, settings.substeps) : 0;
}

void World::fallAsleep(Real dt) {
    if (sleeping && method == StepMethod::Exact)
        m_steps->sleep.settle(m_bodies, m_joints, gravity, dt, sleepSpeed, sleepTime);
    m_report.asleep = m_steps->sleep.count() + m_steps->realtime.resting().asleepCount();
}

StageObserver World::stageObserver() {
    if (!observer) return {};
    return [this](StepStage stage) { observer->after(stage, *this); };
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

void World::Steps::forgetOtherMethod(StepMethod method, std::vector<Body>& bodies) {
    const bool useRealtime = method == StepMethod::Realtime;
    if (useRealtime == realtime.started()) return;

    if (useRealtime) {
        contactForces.clear();
        contactPairs.clear();
        slidingStop = {};
        sleep.wakeAll(bodies);
    } else {
        realtime.clear();
    }
}

void World::Steps::forgetBody(std::vector<Body>& bodies, int body) {
    realtime.forgetBody(body);
    contactForces.forgetBody(body);
    const auto touches = [&](const ContactPair& pair) { return pair.a == body || pair.b == body; };
    contactPairs.erase(std::remove_if(contactPairs.begin(), contactPairs.end(), touches), contactPairs.end());
    if (slidingStop.a == body || slidingStop.b == body) slidingStop = {};
    sleep.forgetBody(bodies, size_t(body));
}

void World::Steps::forgetJoint(std::vector<Body>& bodies, const Joint& joint, size_t index) {
    realtime.forgetJoint(joint, index);
    if (index < reactions.size()) reactions.erase(reactions.begin() + std::ptrdiff_t(index));
    for (const int body : {joint.a, joint.b}) sleep.wake(bodies, size_t(body));
}

JointReaction reaction(const World& world, size_t joint) {
    const std::vector<JointReaction>& reactions = world.m_steps->reactions;
    return joint < reactions.size() ? reactions[joint] : JointReaction{};
}

std::vector<BodyId> overlapShape(const World& world, const ConvexShape& shape, const Transform& pose) {
    std::vector<BodyId> found;
    for (const int body : overlapShape(world.bodies(), shape, pose)) found.push_back(world.idAt(body));
    return found;
}

std::vector<PointForce> contactForces(const World& world) {
    const RealtimeStep& realtime = world.m_steps->realtime;
    ContactForces ofRealtime;
    if (realtime.started()) realtime.observe(ofRealtime);
    const ContactForces& forces = realtime.started() ? ofRealtime : world.m_steps->contactForces;

    std::vector<PointForce> result;
    for (const ContactPair& pair : StepObserver::contactPairs(world)) {
        for (const ContactPoint& point : pair.manifold.points) {
            const auto found = forces.find(idOf(pair, point));
            if (found == forces.end() || !(found->second.normal > 0)) continue;
            result.push_back({world.idAt(pair.a), world.idAt(pair.b), pair.partA, pair.partB, point.id,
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
