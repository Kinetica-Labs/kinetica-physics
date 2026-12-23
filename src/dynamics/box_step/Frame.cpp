// Кадр шага M сверху вниз (BoxStep::run), как b3Solve у Box3D (solver.c): поиск касаний → какие острова стоят → планы и расписание →
// n подшагов → непрерывное столкновение и итог в Body.

#include "FrameEnd.h"
#include "graph/Islands.h"
#include "solver/ConeIslands.h"
#include "solver/EnergyGuard.h"
#include "solver/JointRows.h"
#include "solver/Pillars.h"
#include "threads/ColorPass.h"
#include <dynamics/box_step/BoxStep.h>

#include <algorithm>
#include <optional>

namespace kp::boxstep {
namespace {

bool cpuHasAvx2()
{
#ifdef KP_BOX_W8
    return __builtin_cpu_supports("avx2");
#else
    return false;
#endif
}

Step substepSettings(const SoftStep& soft, float h)
{
    return {h, 1.0f / h, float(soft.pushSpeed), float(soft.bounceSpeed), float(soft.rollingResistance), float(soft.jointHertz),
            float(soft.jointDamping), std::max(1, soft.relaxIterations), std::max(0, soft.impactSweeps)};
}

// Данные кадра — состояния тел, их свойства, касания и решатель — и проходы по ним.
struct Frame {
    std::vector<Body>& bodies;
    const JointSet& joints;
    const SoftStep& soft;
    const StageObserver& observer;
    const ContactSchedule& schedule;
    RestingIslands& resting;
    Vector3 gravity;
    Real dt;
    int n;         // подшагов
    float maxSpin; // рад/с: поворот за кадр не больше π/4
    Step step;
    StepArray<BodyState> states;
    StepArray<BodySolverData> data;
    PairList list;
    std::unique_ptr<WideSolver> wide;
    ContactPlan solvers;
    std::unique_ptr<ConeIslands> cones; // острова, которые решаются точно
    std::unique_ptr<Pillars> pillars;   // столбики в прочих островах
    F3 up{};
    StepArray<int> supports; // касания прохода по опорам (planSupports)
    std::optional<EnergyGuard> guard;

    Frame(std::vector<Body>& all, const JointSet& joined, Vector3 pull, Real time, const SoftStep& settings, const StageObserver& watch,
          ShapePairSearch::Touching& touching, const ContactSchedule& graph, RestingIslands& rests)
        : bodies(all), joints(joined), soft(settings), observer(watch), schedule(graph), resting(rests), gravity(pull), dt(time),
          n(std::max(1, settings.substeps)), maxSpin(0.25f * float(kPi) / float(time)), step(substepSettings(settings, float(time) / float(n))), states(all.size()), data(all.size()),
          list{touching.contacts, touching.edges, data}
    {
        if (gravity.lengthSquare() > 0) up = narrow((-1 / gravity.length()) * gravity);
    }

    // Скорости тел в начале кадра.
    void start(ColorPass round)
    {
        round.run(FrameStage::states, bodies.size(), kParallelBodies, 32, [&](size_t begin, size_t end) {
            for (size_t i = begin; i < end; ++i)
                states[i].v = narrow(bodies[i].linearVelocity()), states[i].w = narrow(bodies[i].angularVelocity()), states[i].deltaRotation.w = 1;
        });
    }

    // Свойства тел на кадр; тело стоящего острова — как неподвижное. Летит тело без касаний и сочленений: решатель его не трогает, и
    // сдвиг за подшаг можно взять точным.
    void weigh(const Islands& islands, ColorPass round)
    {
        round.run(FrameStage::properties, bodies.size(), kParallelBodies, 32, [&](size_t begin, size_t end) {
            for (size_t i = begin; i < end; ++i) {
                if (!resting.any() || !resting.rests(int(i))) {
                    data[i] = properties(bodies[i], gravity, step.h), data[i].flight = data[i].dynamic && !islands.touched(int(i));
                    continue;
                }
                states[i] = {}, states[i].deltaRotation.w = 1, data[i].dampV = data[i].dampW = 1;
            }
        });
        for (const Joint& joint : joints) data[size_t(joint.a)].flight = data[size_t(joint.b)].flight = false;
    }

    // Кто решает какое касание.
    void plan(const Islands& islands, const ColorPass& round)
    {
        supports = planSupports(list, up, float(soft.supportRatio));
#ifdef KP_BOX_W8
        if (cpuHasAvx2() && !(soft.rollingResistance > 0) && soft.conePoints > 0) {
            solvers.exact = planCones(list, states, joints, islands, size_t(soft.conePoints));
            solvers.stacked = planPillars(list, states, solvers.exact, up, step.h, round);
        }
#endif
        supports.erase(std::remove_if(supports.begin(), supports.end(), [&](int contact) { return !solvers.passes(size_t(contact)); }), supports.end());
    }

    // Удары упругих тел по очереди, затем решатель кадра — пачки по 8 или поштучный. Возвращает, нужен ли общий подшаг.
    bool buildSolver()
    {
        if (list.bounce && step.impactSweeps > 0) propagateImpacts(list, states, float(dt), step.bounceSpeed, step.impactSweeps);
        if (list.bounce) armBounce(list, states);
#ifdef KP_BOX_W8
        if (cpuHasAvx2()) wide = makeWide(list, schedule, step);
        if (!solvers.exact.empty()) makeConeIslands();
        if (!solvers.stacked.empty()) pillars = makePillars(list, solvers.stacked, bodies, states, step, maxSpin, n);
#endif
        if (!wide) prepareAllScalar(list, step);
        const bool moving = std::any_of(data.begin(), data.end(), [](const BodySolverData& body) { return body.moving && !body.island; });
        return !schedule.batches.empty() || moving || pillars;
    }

#ifdef KP_BOX_W8
    void makeConeIslands()
    {
        for (size_t c = 0; c < solvers.exact.size(); ++c) {
            if (solvers.exact[c] < 0) continue;
            const ContactEdge& edge = list.edges[c];
            data[size_t(edge.a)].island |= edge.dynamicA, data[size_t(edge.b)].island |= edge.dynamicB;
        }
        cones = makeCones(list, solvers.exact, size_t(WorkerPool::shared().threads()));
    }
#endif

    // n подшагов: общий подшаг по областям и рядом с ним острова, каждый своим заданием, — общих тел у них нет.
    void advance(JointRows& rows, bool shared, ColorPass round)
    {
        const size_t alone = cones ? cones->jobs() : 0;
        const auto island = [&](size_t k) { cones->solve(k, list, bodies, states, step, maxSpin, n, resting); };
        if (shared) return round.alongside(FrameStage::islands, alone, island, [&] { shareSubsteps(rows, round); });
        if (alone) round.jobs(FrameStage::islands, alone, island);
        // Наблюдатель по-прежнему видит пять стадий каждого подшага; время островов — в первой стадии «силы».
        for (int i = 0; i < n; ++i)
            for (auto stage : {StepStage::Forces, StepStage::WarmStart, StepStage::Normals, StepStage::Motion, StepStage::Friction}) notify(observer, stage);
    }

    void shareSubsteps(JointRows& rows, ColorPass& round)
    {
        for (int i = 0; i < n; ++i) substep(rows, round);
        if (list.bounce)
            for (int i = 0; i < 2; ++i) solveContacts(Pass::bounce, round);
    }

    // Стадии подшага: скорости от сил → тёплый старт → толчок и сдвиг из глубины → расслабление с трением → столбики точно → не выросла ли
    // от касаний энергия → сдвиг поз по скоростям. У Box3D расслабление — после сдвига: там толчок выталкивает из глубины скоростью, и её надо снять.
    // Здесь снимать нечего, а сдвиг не той скоростью, что останется, прибавлял энергию: пирамиде — 0,28 Дж за кадр. У сочленений скорость
    // поправки есть, и расслабляются они после сдвига.
    void substep(JointRows& rows, ColorPass& round)
    {
        round.move(data.size(), [&](size_t begin, size_t end) {
            for (size_t i = begin; i < end; ++i)
                if (data[i].dynamic && !data[i].island) integrateVelocity(states[i], data[i], bodies[i], step.h);
            guard->remember(states, begin, end);
        });
        notify(observer, StepStage::Forces);

        rows.apply(states, Pass::warm, step);
        if (pillars) pillars->warm(round);
        solveContacts(Pass::warm, round);
        notify(observer, StepStage::WarmStart);

        rows.apply(states, Pass::push, step);
        solveContacts(Pass::push, round);
        applySupports(list, supports, states, up);
        notify(observer, StepStage::Normals);

        for (int i = 0; i < step.relaxIterations; ++i) solveContacts(Pass::relax, round);
        if (pillars) pillars->settle(round);
        if (guard->settle(states, round)) lessenLoads();
        notify(observer, StepStage::Friction);

        if (wide) {
            wide->move(states, data, step.h, maxSpin, round);
        } else {
            round.move(data.size(), [&](size_t begin, size_t end) {
                for (size_t i = begin; i < end; ++i)
                    if (data[i].moving && !data[i].island) integratePosition(states[i], step.h, spinLimit(data[i], maxSpin));
            });
        }
        notify(observer, StepStage::Motion);

        rows.follow(bodies, states);
        for (int i = 0; i < step.relaxIterations; ++i) rows.apply(states, Pass::relax, step);
    }

    void lessenLoads()
    {
        if (wide) wide->lessen(list, *guard);
        for (ScalarContactConstraint& contact : list.scalar) contact.load.scale(guard->share(list.edges[size_t(contact.contact)]));
    }

    void solveContacts(Pass pass, ColorPass& round)
    {
        if (wide) {
            wide->run(list, states, step, pass, round);
            return;
        }
        round.contacts(schedule, [&](size_t begin, size_t end) {
            for (size_t i = begin; i < end; ++i)
                for (int k = 0; k < schedule.batches[i].count; ++k) scalarPass(list.scalar[size_t(schedule.batches[i].contact[size_t(k)])], states, step, pass);
        });
    }

    // Импульсы — в касания: с них начнёт следующий кадр.
    void storeLoads(const ColorPass& round)
    {
        if (pillars) pillars->finish(round);
        if (wide) return wide->finish(list);
        for (const Batch& batch : schedule.batches)
            for (int k = 0; k < batch.count; ++k) storeScalar(list, list.scalar[size_t(batch.contact[size_t(k)])]);
    }
};

// Состояния тел кадра видны приборам (BoxStep::live), пока кадр жив.
struct LiveStates {
    const BodyState*& states;
    size_t& count;
    LiveStates(const BodyState*& to, size_t& size, const StepArray<BodyState>& from) : states(to), count(size) { states = from.data(), count = from.size(); }
    ~LiveStates() { states = nullptr, count = 0; }
};

} // namespace
} // namespace kp::boxstep

namespace kp {

void BoxStep::run(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt, const SoftStep& soft, const SleepRule& sleep, const StageObserver& observer)
{
    using namespace boxstep;
    if (!(dt > 0)) return;
    m_started = true;
    for (const Joint& joint : joints) joint.applyDrive(bodies, dt); // постоянный привод — импульсом за кадр, как в K
    WorkerPool::shared(); // потоки берут режим чисел у того, кто их создал: пул — до FTZ
    const ScopedFloatControl floatMode(FloatControl::read().flush());
    const StageObserver watch = floatMode.external(observer);
    std::swap(m_now, m_last);
    Frame frame(bodies, joints, gravity, dt, soft, watch, m_now, m_schedule, m_resting);
    const LiveStates live(m_live, m_liveCount, frame.states);

    const auto search = [&](ColorPass round) {
        frame.start(round);
        const auto found = m_geometry.collect(bodies, frame.states, joints, {soft.edgeSlop, dt}, m_last, m_now, round.task);
        frame.list.bounce = found.bounce, frame.list.sameTopology = found.sameTopology;
        notify(watch, StepStage::Pairs);
    };
    const auto solve = [&](ColorPass round) {
        frame.list.task = round.task;
        const Islands islands(bodies, m_now.edges, joints);
        const RestingIslands::Around around{bodies, joints, m_now.edges, islands, m_geometry};
        m_resting.begin(around, m_last.edges, gravity, Real(frame.step.h));
        frame.list.sameTopology &= !m_resting.any();
        frame.weigh(islands, round);
        JointRows rows(joints, bodies, frame.data, m_jointImpulses);
        frame.plan(islands, round);
        updateSchedule(m_schedule, frame.list, m_geometry, frame.solvers);
        const bool shared = frame.buildSolver();
        if (shared) frame.guard.emplace(frame.list, bodies, joints, islands);
        m_wideContacts = frame.wide ? frame.wide->wideContacts() : 0;
        notify(watch, StepStage::Contacts);
        frame.advance(rows, shared, round);
        rows.store(frame.states, m_reactions, frame.n);
        frame.storeLoads(round);
        m_resting.lull(around, frame.states, sleep, dt);
        FrameEnd{frame.list, joints, m_geometry, frame.states, bodies, float(dt) * narrow(gravity)}.run();
    };

    if (pooled(bodies.size(), kParallelBodies) || m_geometry.parallelSearch()) runSolver([&](ColorPass round) { search(round), solve(round); });
    else if (search({}); pooled(m_now.edges.size(), kPooledContacts)) runSolver(solve);
    else solve({});
    notify(watch, StepStage::Memory);
}

} // namespace kp
