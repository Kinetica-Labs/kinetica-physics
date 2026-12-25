// Один кадр основного шага, сверху вниз. Порядок стадий — как в b3Solve у Box3D (solver.c):
//
//   найти касания → отложить стоящие острова → решить, кто считает какое касание → подшаги →
//   усыпить затихшие острова → остановить быстрые тела у препятствий и записать позы.

#include "RealtimeStep.h"

#include "ElasticImpacts.h"
#include "FrameData.h"
#include "FrameEnd.h"
#include "FrameSolver.h"
#include "ObserverFloatMode.h"
#include "dynamics/islands/Islands.h"

namespace kp {
namespace {

// Пока кадр считается, приборы видят состояния его тел (RealtimeStep::liveBody).
class LiveStates {
public:
    LiveStates(const BodyState*& shown, size_t& count, const StepArray<BodyState>& states)
        : m_shown(shown), m_count(count) {
        m_shown = states.data();
        m_count = states.size();
    }
    ~LiveStates() {
        m_shown = nullptr;
        m_count = 0;
    }

private:
    const BodyState*& m_shown;
    size_t& m_count;
};

} // namespace

void RealtimeStep::run(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt,
                       const StepSettings& settings, const SleepRule& sleep, const StageObserver& observer) {
    if (!(dt > 0)) return;
    m_started = true;
    for (const Joint& joint : joints) joint.applyDrive(bodies, dt); // привод постоянной силы — импульсом за кадр

    WorkerPool::shared(); // потоки перенимают режим чисел у того, кто их создал: пул — раньше смены режима
    const ScopedFloatControl floatMode(FloatControl::read().withFlushToZero());
    const StageObserver watch = inCallersFloatMode(floatMode, observer);

    std::swap(m_now, m_last);
    FrameData frame(bodies, joints, gravity, dt, settings, watch, m_now);
    const LiveStates live(m_live, m_liveCount, frame.states);

    const auto find = [&](StageRunner runner) { findContacts(frame, runner); };
    const auto solve = [&](StageRunner runner) { solveFrame(frame, sleep, runner); };
    if (shouldRunParallel(bodies.size(), kParallelBodies) || m_contactSearch.parallelSearch()) {
        runOnWorkers([&](StageRunner runner) {
            find(runner);
            solve(runner);
        });
    } else {
        find({});
        if (shouldRunParallel(m_now.edges.size(), kMinContactsForPool))
            runOnWorkers(solve);
        else
            solve({});
    }
    notify(watch, StepStage::Memory);
}

void RealtimeStep::findContacts(FrameData& frame, StageRunner runner) {
    frame.readVelocities(runner);
    const ContactSearch::Rules rules{frame.settings.edgeSlop, frame.dt};
    const ContactSearch::Summary found = m_contactSearch.findContacts(frame.bodies, frame.states, frame.joints, rules,
                                                                      m_last, m_now, runner.scheduler);
    frame.contacts.hasRestitution = found.hasRestitution;
    frame.contacts.sameTopology = found.sameTopology;
    notify(frame.observer, StepStage::Pairs);
}

void RealtimeStep::solveFrame(FrameData& frame, const SleepRule& sleep, StageRunner runner) {
    frame.contacts.scheduler = runner.scheduler;

    const Islands islands(frame.bodies, m_now.edges, frame.joints);
    const RestingIslands::FrameContext context{frame.bodies, frame.joints, m_now.edges, islands, m_contactSearch};
    m_resting.findResting(context, m_last.edges, frame.gravity, frame.step.h);
    frame.contacts.sameTopology &= !m_resting.hasResting();
    frame.setBodyData(islands, m_resting, runner);
    ElasticImpacts impacts(frame);
    if (frame.contacts.hasRestitution) impacts.strike();

    JointSolver jointSolver(frame.joints, frame.bodies, frame.bodyData, m_jointImpulses, frame.step.h);
    FrameSolver solver(frame, m_schedule, m_resting);
    const ContactPlan& plan = solver.planContacts(islands, jointSolver.pointLocks(), runner);
    jointSolver.acceptPlan(frame.bodies);
    updateSchedule(m_schedule, frame.contacts, m_contactSearch, plan);
    solver.prepare(islands, jointSolver.pointLocks());
    m_wideContacts = solver.wideContacts();
    notify(frame.observer, StepStage::Contacts);

    solver.runSubsteps(jointSolver, runner);
    jointSolver.finishFrame(frame.states, m_reactions, frame.substeps);
    solver.storeImpulses(runner);
    impacts.restoreFrameStart();

    m_resting.putToSleep(context, frame.states, sleep, frame.dt);
    const Float3 gravityDt = float(frame.dt) * toFloat(frame.gravity);
    FrameEnd{frame.contacts, frame.joints, m_contactSearch, frame.states, frame.bodies, gravityDt}.run();
}

} // namespace kp
