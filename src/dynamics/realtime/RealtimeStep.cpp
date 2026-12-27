// Один кадр основного шага. Читается сверху вниз: run → findContacts → solveFrame.
// Порядок стадий — как в b3Solve у Box3D (solver.c).

#include "RealtimeStep.hpp"

#include "ElasticImpacts.hpp"
#include "FrameData.hpp"
#include "FrameEnd.hpp"
#include "FrameSolver.hpp"
#include "ObserverFloatMode.hpp"
#include "dynamics/Islands.hpp"

namespace kp {

void RealtimeStep::run(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt,
                       const StepSettings& settings, const SleepRule& sleep, const StageObserver& observer) {
    if (!(dt > 0)) return;
    m_started = true;
    m_substepTime = dt / std::max(1, settings.substeps);

    // Потоки перенимают режим чисел у того, кто их создал: пул — раньше смены режима.
    WorkerPool::shared();
    const ScopedFloatControl floatMode(FloatControl::read().withFlushToZero());
    const StageObserver watch = inCallersFloatMode(floatMode, observer);

    // Приводы с постоянной силой толкают тела сразу за весь кадр.
    for (const Joint& joint : joints) joint.applyDrive(bodies, dt);

    // Касания прошлого кадра дают начальные импульсы этому.
    std::swap(m_now, m_last);

    FrameData frame(bodies, joints, gravity, dt, settings, watch, m_now);
    runStages(frame, sleep);
    notify(watch, StepStage::Memory);
}

void RealtimeStep::forgetBody(int body) {
    size_t kept = 0;
    for (size_t c = 0; c < m_now.edges.size(); ++c) {
        const ContactEdge edge = m_now.edges[c];
        if (edge.a == body || edge.b == body) {
            m_resting.disturb(size_t(edge.a == body ? edge.b : edge.a));
            continue;
        }
        m_now.contacts[kept] = m_now.contacts[c];
        m_now.edges[kept++] = edge;
    }
    m_now.contacts.resize(kept);
    m_now.edges.resize(kept);
    m_schedule = {}; // составлено по прежним номерам касаний
    m_resting.disturb(size_t(body));
    m_contactSearch.forgetBody(body);
}

void RealtimeStep::forgetJoint(const Joint& joint, size_t index) {
    const auto place = std::ptrdiff_t(index);
    if (index < m_jointImpulses.size()) m_jointImpulses.erase(m_jointImpulses.begin() + place);
    if (index < m_reactions.size()) m_reactions.erase(m_reactions.begin() + place);
    m_resting.forgetJoint(joint, index);
}

// Маленький кадр считает один поток: раздать работу дороже, чем сделать её.
void RealtimeStep::runStages(FrameData& frame, const SleepRule& sleep) {
    const bool manyBodies = shouldRunParallel(frame.bodies.size(), kParallelBodies);
    if (manyBodies || m_contactSearch.parallelSearch()) {
        runOnWorkers([&](StageRunner runner) {
            findContacts(frame, runner);
            solveFrame(frame, sleep, runner);
        });
        return;
    }

    findContacts(frame, {});

    const bool manyContacts = shouldRunParallel(m_now.edges.size(), kMinContactsForPool);
    if (manyContacts)
        runOnWorkers([&](StageRunner runner) { solveFrame(frame, sleep, runner); });
    else
        solveFrame(frame, sleep, {});
}

void RealtimeStep::findContacts(FrameData& frame, StageRunner runner) {
    frame.readVelocities(runner);

    const ContactSearch::Rules rules{frame.settings.edgeSlop, frame.dt};
    const ContactSearch::Summary found = m_contactSearch.findContacts(frame.bodies, frame.states, frame.joints, rules,
                                                                      m_last, m_now, runner.scheduler);
    frame.contacts.placement = &m_contactSearch.placement();
    frame.contacts.hasRestitution = found.hasRestitution;
    frame.contacts.sameTopology = found.sameTopology;
    notify(frame.observer, StepStage::Pairs);
}

void RealtimeStep::solveFrame(FrameData& frame, const SleepRule& sleep, StageRunner runner) {
    frame.contacts.scheduler = runner.scheduler;

    // Разбить тела на острова. Остров, который стоит на месте, решать не нужно.
    const Islands islands(frame.bodies, m_now.edges, frame.joints);
    const RestingIslands::FrameContext context{frame.bodies, frame.joints, m_now.edges, islands, m_contactSearch};
    m_resting.findResting(context, m_last.edges, frame.gravity, frame.step.h);
    frame.contacts.sameTopology &= !m_resting.hasResting();
    frame.setBodyData(islands, m_resting, runner);

    // Упругие удары — до подшагов, каждый в свой миг.
    ElasticImpacts impacts(frame);
    if (frame.contacts.hasRestitution) impacts.strike();

    // Решить, какой решатель берёт какое касание и какое сочленение.
    JointSolver jointSolver(frame.joints, frame.bodies, frame.bodyData, m_jointImpulses, frame.step.h);
    FrameSolver solver(frame, m_schedule, m_resting);
    const ContactPlan& plan = solver.planContacts(islands, jointSolver.pointLocks(), runner);
    jointSolver.acceptPlan(frame.bodies);
    updateSchedule(m_schedule, frame.contacts, m_contactSearch, plan);
    solver.prepare(islands, jointSolver.pointLocks());
    m_wideContacts = solver.wideContacts();
    notify(frame.observer, StepStage::Contacts);

    // Подшаги: силы, импульсы касаний и сочленений, сдвиг тел.
    solver.runSubsteps(jointSolver, runner);

    // Запомнить импульсы: с них начнётся следующий кадр.
    jointSolver.finishFrame(frame.states, m_reactions, frame.substeps);
    solver.storeImpulses(runner);
    impacts.restoreFrameStart();

    // Усыпить острова, которые затихли.
    m_resting.putToSleep(context, frame.states, sleep, frame.dt);

    // Остановить быстрые тела у препятствий и записать новые позы.
    const Float3 gravityDt = float(frame.dt) * toFloat(frame.gravity);
    FrameEnd{frame.contacts, frame.joints, m_contactSearch, frame.states, frame.bodies, gravityDt}.run();
}

} // namespace kp
