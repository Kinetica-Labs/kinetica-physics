#include "FrameSolver.hpp"

#include "dynamics/linkage/LinkageStretch.hpp"
#include "body/PoseIntegration.hpp"
#include "dynamics/cone_solver/ConePlan.hpp"
#include "dynamics/cone_solver/PillarPlan.hpp"
#include "dynamics/Islands.hpp"
#include "dynamics/sequential_impulse/HeavyOnLight.hpp"
#include "dynamics/sequential_impulse/ScalarContactSolver.hpp"
#include "dynamics/sequential_impulse/SchedulePass.hpp"

#include <algorithm>

namespace kp {
namespace {

// Точный решатель и проходы по восемь площадок собраны с командами AVX2. Без этих команд все касания решаются
// поштучными проходами, и ответ тогда другой.
#ifdef KP_WIDE_SOLVER
constexpr bool kBuiltWithAvx2 = true;
bool cpuHasAvx2() { return __builtin_cpu_supports("avx2"); }
#else
constexpr bool kBuiltWithAvx2 = false;
bool cpuHasAvx2() { return false; }
#endif

// Точному решателю есть что решать: касания или, если их нет, одни ползуны и приводы.
bool hasConeIslands(const ContactPlan& plan, const StepArray<PointLockRow>& joints) {
    return !plan.coneIsland.empty() ||
           std::any_of(joints.begin(), joints.end(), [](const PointLockRow& joint) { return joint.coneIsland >= 0; });
}

} // namespace

const ContactPlan& FrameSolver::planContacts(const Islands& islands, StepArray<PointLockRow>& joints,
                                             const StageRunner& runner) {
    const FrameData& frame = m_frame;
    m_supports = planSupports(frame.contacts, frame.up, float(frame.settings.supportRatio));

    if constexpr (kBuiltWithAvx2) {
        const bool exact = frame.settings.conePoints > 0 && !(frame.settings.rollingResistance > 0);
        if (cpuHasAvx2() && exact) {
            const size_t mostPoints = size_t(frame.settings.conePoints);
            m_plan.coneIsland = planConeIslands(frame.contacts, frame.states, frame.joints, joints, islands,
                                                mostPoints);
            giveJointsToConeIslands(islands, joints);
            m_plan.pillar = planPillars(frame.contacts, frame.states, m_plan.coneIsland, frame.up, frame.step.h,
                                        runner);
        }
    }

    const auto solvedExactly = [&](int contact) { return !m_plan.isSolvedByPasses(contact); };
    m_supports.erase(std::remove_if(m_supports.begin(), m_supports.end(), solvedExactly), m_supports.end());
    return m_plan;
}

// Сочленения островов, которые решаются точно, решаются там же. Предел вращения рвал бы их: конец цепи крутится быстро.
void FrameSolver::giveJointsToConeIslands(const Islands& islands, StepArray<PointLockRow>& joints) {
    if (joints.empty() || !hasConeIslands(m_plan, joints)) return;
    StepArray<char> isExact(m_frame.bodyData.size(), 0);
    for (const int island : m_plan.coneIsland)
        if (island >= 0) isExact[island] = 1;
    for (const PointLockRow& joint : joints)
        if (joint.coneIsland >= 0) isExact[joint.coneIsland] = 1;
    StepArray<StepArray<int>> taken(1);
    for (size_t j = 0; j < joints.size(); ++j) {
        PointLockRow& joint = joints[j];
        const int island = islands.of(joint.isDynamicA ? joint.a : joint.b);
        if (!isExact[island]) continue;
        joint.coneIsland = island;
        m_frame.bodyData[joint.a].fastRotation = m_frame.bodyData[joint.b].fastRotation = true;
        taken[0].push_back(int(j));
    }
    steadyOverstretched(taken, joints, m_frame.joints, m_frame.bodies, m_frame.bodyData, m_frame.step.h);
}

void FrameSolver::prepare(const Islands& islands, const StepArray<PointLockRow>& joints) {
    FrameData& frame = m_frame;
    buildSolvers(joints);

    const auto movesByPasses = [](const BodySolverData& body) { return body.isMovable && !body.isInConeIsland; };
    m_hasSharedSubstep = !m_schedule.batches.empty() || m_pillars ||
                         std::any_of(frame.bodyData.begin(), frame.bodyData.end(), movesByPasses);
    if (m_hasSharedSubstep) m_guard.emplace(frame.contacts, frame.bodies, frame.joints, islands);
}

void FrameSolver::buildSolvers(const StepArray<PointLockRow>& joints) {
    FrameData& frame = m_frame;
    if constexpr (kBuiltWithAvx2) {
        if (cpuHasAvx2()) m_wide = makeWideSolver(frame.contacts, m_schedule, frame.step);
        if (hasConeIslands(m_plan, joints)) {
            markConeIslandBodies(joints);
            const size_t threads = size_t(WorkerPool::shared().threads());
            m_coneIslands = makeConeIslands(frame.contacts, m_plan.coneIsland, joints, threads);
        }
        if (!m_plan.pillar.empty())
            m_pillars = makePillars(frame.contacts, m_plan.pillar, frame.bodies, frame.states, frame.step,
                                    frame.maxSpin, frame.substeps);
    }
    if (!m_wide) prepareScalarContacts(frame.contacts, frame.step);
}

// Тело такого острова общий подшаг не трогает.
void FrameSolver::markConeIslandBodies(const StepArray<PointLockRow>& joints) {
    for (size_t c = 0; c < m_plan.coneIsland.size(); ++c) {
        if (m_plan.coneIsland[c] < 0) continue;
        const ContactEdge& edge = m_frame.contacts.edges[c];
        m_frame.bodyData[edge.a].isInConeIsland |= edge.isActiveA;
        m_frame.bodyData[edge.b].isInConeIsland |= edge.isActiveB;
    }
    for (const PointLockRow& joint : joints) {
        if (joint.coneIsland < 0) continue;
        m_frame.bodyData[joint.a].isInConeIsland |= joint.isDynamicA;
        m_frame.bodyData[joint.b].isInConeIsland |= joint.isDynamicB;
    }
}

void FrameSolver::runSubsteps(JointSolver& jointSolver, StageRunner runner) {
    FrameData& frame = m_frame;
    const size_t jobs = m_coneIslands ? m_coneIslands->jobs() : 0;
    const auto solveIslands = [&](size_t job) {
        m_coneIslands->solve(job, frame.contacts, frame.bodies, frame.states, frame.step, frame.maxSpin, frame.substeps,
                             frame.joints, jointSolver.pointLocks(), m_resting);
    };

    if (m_hasSharedSubstep) {
        runner.runJobsWhile(FrameStage::Islands, jobs, solveIslands, [&] {
            for (int i = 0; i < frame.substeps; ++i) substep(jointSolver, runner);
        });
        return;
    }

    if (jobs) runner.runJobs(FrameStage::Islands, jobs, solveIslands);
    // Подшаги прошли внутри заданий. Прибор всё равно видит пять стадий каждого; время островов — в первой.
    for (int i = 0; i < frame.substeps; ++i)
        for (const StepStage stage :
             {StepStage::Forces, StepStage::WarmStart, StepStage::Normals, StepStage::Motion, StepStage::Friction})
            notify(frame.observer, stage);
}

// Силы → тёплый старт → опора → трение → столбики → сверка энергии → сдвиг поз.
//
// У Box3D трение (relax) идёт после сдвига поз: там из глубины выталкивает скорость, и её надо потом
// снять. Здесь глубину убирает сдвиг поз, снимать нечего, а сдвиг не той скоростью, что останется,
// прибавлял бы энергию. У сочленений скорость поправки есть, поэтому их расслабление — после сдвига.
void FrameSolver::substep(JointSolver& jointSolver, StageRunner& runner) {
    FrameData& frame = m_frame;
    applyForces(runner);
    notify(frame.observer, StepStage::Forces);

    jointSolver.solve(frame.states, SolverPass::WarmStart, frame.step);
    if (m_pillars) m_pillars->applyWarmStart(runner);
    solveContacts(SolverPass::WarmStart, runner);
    notify(frame.observer, StepStage::WarmStart);

    jointSolver.solve(frame.states, SolverPass::PushOut, frame.step);
    solveContacts(SolverPass::PushOut, runner);
    applySupports(frame.contacts, m_supports, frame.states, frame.up);
    notify(frame.observer, StepStage::Normals);

    for (int i = 0; i < frame.step.relaxIterations; ++i) solveContacts(SolverPass::Relax, runner);
    if (m_pillars) m_pillars->solveContacts(runner);
    if (m_guard->limitEnergyGrowth(frame.states, runner)) scaleImpulses();
    notify(frame.observer, StepStage::Friction);

    startFreeTurns(runner);
    integratePoses(runner);
    finishFreeTurns(runner);
    notify(frame.observer, StepStage::Motion);

    jointSolver.refreshPoses(frame.bodies, frame.states);
    for (int i = 0; i < frame.step.relaxIterations; ++i) jointSolver.solve(frame.states, SolverPass::Relax, frame.step);
}

void FrameSolver::applyForces(StageRunner& runner) {
    FrameData& frame = m_frame;
    runner.runMotion(frame.bodyData.size(), [&](size_t begin, size_t end) {
        for (size_t i = begin; i < end; ++i) {
            const BodySolverData& data = frame.bodyData[i];
            if (data.isDynamic && !data.isInConeIsland) integrateVelocity(frame.states[i], data, frame.step.h);
        }
        m_guard->recordFreeVelocities(frame.states, begin, end);
    });
}

void FrameSolver::solveContacts(SolverPass pass, StageRunner& runner) {
    FrameData& frame = m_frame;
    if (m_wide) {
        m_wide->run(frame.contacts, frame.states, frame.step, pass, runner);
        return;
    }
    forEachLevel(runner, m_schedule, [&](size_t begin, size_t end) {
        for (size_t i = begin; i < end; ++i) {
            const ContactBatch& batch = m_schedule.batches[i];
            for (int k = 0; k < batch.contactCount; ++k)
                scalarPass(frame.contacts.scalarConstraints[batch.contact[k]], frame.states, frame.step, pass);
        }
    });
}

// Касания острова прибавили бы ему энергии: все его импульсы уменьшаются в одну долю.
void FrameSolver::scaleImpulses() {
    ContactList& contacts = m_frame.contacts;
    if (m_wide) m_wide->scaleImpulses(contacts, *m_guard);
    for (ScalarContactConstraint& contact : contacts.scalarConstraints)
        contact.impulses.scale(m_guard->impulseFraction(contacts.edges[contact.contactIndex]));
}

// visit(i) для каждого тела, потоками.
template<class Visit> static void forEachBody(StageRunner& runner, size_t count, const Visit& visit) {
    runner.runMotion(count, [&](size_t begin, size_t end) {
        for (size_t i = begin; i < end; ++i) visit(i);
    });
}

// Поворачивается ли тело в общем подшаге с меняющейся угловой скоростью.
static bool turnsFreely(const BodySolverData& data) { return data.hasGyroscopicTorque && !data.isInConeIsland; }

// Угловая скорость тела с неравными главными моментами меняется, пока оно поворачивается. Считается это после толчков
// касаний и сочленений, той скоростью, с которой тело и повернётся: иначе связанные тела, кувыркаясь, теряли до 38 %
// энергии за 100 с.
void FrameSolver::startFreeTurns(StageRunner& runner) {
    FrameData& frame = m_frame;
    m_spinsAfterTurn.resize(frame.bodyData.size());
    forEachBody(runner, frame.bodyData.size(), [&](size_t i) {
        const BodySolverData& data = frame.bodyData[i];
        if (!turnsFreely(data)) return;
        BodyState& state = frame.states[i];
        capSpeed(state.angularVelocity, spinLimit(data, frame.maxSpin));
        const auto orientation = product(state.deltaRotation, toFloat(frame.bodies[i].orientation));
        const FreeTurn turn = freeTurn(state.angularVelocity, orientation, data, frame.step.h);
        state.angularVelocity = turn.middle;
        m_spinsAfterTurn[i] = turn.end;
    });
}

void FrameSolver::finishFreeTurns(StageRunner& runner) {
    FrameData& frame = m_frame;
    forEachBody(runner, frame.bodyData.size(), [&](size_t i) {
        if (turnsFreely(frame.bodyData[i])) frame.states[i].angularVelocity = m_spinsAfterTurn[i];
    });
}

void FrameSolver::integratePoses(StageRunner& runner) {
    FrameData& frame = m_frame;
    if (m_wide) {
        m_wide->integratePoses(frame.states, frame.bodyData, frame.step.h, frame.maxSpin, runner);
        return;
    }
    forEachBody(runner, frame.bodyData.size(), [&](size_t i) {
        const BodySolverData& data = frame.bodyData[i];
        if (data.isMovable && !data.isInConeIsland)
            integratePosition(frame.states[i], frame.step.h, spinLimit(data, frame.maxSpin));
    });
}

void FrameSolver::storeImpulses(const StageRunner& runner) {
    ContactList& contacts = m_frame.contacts;
    if (m_pillars) m_pillars->finishFrame(runner);
    if (m_wide) {
        m_wide->storeImpulses(contacts);
        return;
    }
    for (const ContactBatch& batch : m_schedule.batches)
        for (int k = 0; k < batch.contactCount; ++k)
            storeScalarImpulses(contacts, contacts.scalarConstraints[batch.contact[k]]);
}

} // namespace kp
