// Кадр шага M сверху вниз (BoxStep::runFrame), как b3Solve у Box3D (solver.c): поиск пар → подготовка касаний →
// расписание → n подшагов → непрерывное столкновение и итог в Body.

#include "contact/Recycle.h"
#include "solver/JointRows.h"
#include "threads/ColorPass.h"

#include <algorithm>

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
    return {h, 1.0f / h, float(soft.pushSpeed), float(soft.bounceSpeed), float(soft.rollingResistance), float(soft.contactHertz),
            float(soft.contactDamping), float(soft.jointHertz), float(soft.jointDamping), float(soft.anchorTurn), std::max(1, soft.relaxIterations),
            std::max(0, soft.impactSweeps)};
}

// Данные кадра — состояния тел, их свойства, касания и решатель — и проходы по ним.
struct Frame {
    Step step;
    StepArray<BodyState> states;
    StepArray<BodySolverData> data;
    PairList list;
    std::unique_ptr<WideSolver> wide;
    const StageObserver& observer;
    const ContactSchedule& schedule;
    F3 up{};
    StepArray<int> supports; // касания прохода по опорам (planSupports)

    Frame(const std::vector<Body>& bodies, Vector3 gravity, const SoftStep& soft, float h, const StageObserver& watch,
          const ContactSchedule& graph, ColorPass round)
        : step(substepSettings(soft, h)), states(bodies.size()), data(bodies.size()), observer(watch), schedule(graph)
    {
        list.task = round.task;
        if (gravity.lengthSquare() > 0) up = narrow((-1 / gravity.length()) * gravity);
        round.run(FrameStage::properties, bodies.size(), kParallelBodies, 32, [&](size_t begin, size_t end) {
            for (size_t i = begin; i < end; ++i) {
                states[i].v = narrow(bodies[i].linearVelocity());
                states[i].w = narrow(bodies[i].angularVelocity());
                states[i].deltaRotation.w = 1;
                data[i] = properties(bodies[i], gravity, h);
            }
        });
    }

    // Касания прохода по опорам (Supports.cpp); true — их нет.
    bool planSupports(const SoftStep& soft)
    {
        supports = boxstep::planSupports(list, data, up, float(soft.supportRatio));
        return supports.empty();
    }

    // Удары упругих тел по очереди (dt — кадр, с), затем решатель кадра — пачки по 8 или поштучный. Возвращает, нужен ли
    // общий подшаг.
    bool buildSolver(bool avx2, float dt)
    {
        if (step.impactSweeps > 0 && list.bounce) propagateImpacts(list, states, data, dt, step.bounceSpeed, step.impactSweeps);
#ifdef KP_BOX_W8
        if (avx2) wide = makeWide(list, schedule);
#endif
        if (!wide) prepareAllScalar(list);
        return markIslands();
    }

    // Тела островов решают их задания; общий подшаг нужен, если остались общие пачки или движущиеся тела.
    bool markIslands()
    {
        for (int body : schedule.islandBodies) data[size_t(body)].island = true;
        bool shared = schedule.sharedBatches > 0;
        for (const BodySolverData& body : data) shared |= body.moving && !body.island;
        return shared;
    }

    // n подшагов: сначала острова, каждый своим заданием, затем общий подшаг по стадиям цветов.
    void advance(const std::vector<Body>& bodies, JointRows& joints, float maxSpin, int n, bool shared, ColorPass round)
    {
        if (!schedule.islands.empty())
            round.jobs(FrameStage::islands, schedule.islands.size(), [&](size_t k) { solveIslandGroup(k, bodies, maxSpin, n); });
        // Наблюдатель по-прежнему видит пять стадий каждого подшага; время островов — в первой стадии «силы».
        if (!shared) {
            for (int i = 0; i < n; ++i)
                for (auto stage : {StepStage::Forces, StepStage::WarmStart, StepStage::Normals, StepStage::Motion, StepStage::Friction})
                    notify(observer, stage);
            return;
        }
        for (int i = 0; i < n; ++i) substep(bodies, joints, maxSpin, round);
        if (list.bounce)
            for (int i = 0; i < 2; ++i) solveContacts(Pass::bounce, round);
    }

    // Стадии подшага, как b3SolverStageType у Box3D: скорости от сил → тёплый старт → решение с поправкой глубины →
    // сдвиг поз → расслабление без поправки.
    void substep(const std::vector<Body>& bodies, JointRows& joints, float maxSpin, ColorPass& round)
    {
        round.move(data.size(), [&](size_t begin, size_t end) {
            for (size_t i = begin; i < end; ++i)
                if (data[i].dynamic && !data[i].island) integrateVelocity(states[i], data[i], bodies[i], step.h);
        });
        notify(observer, StepStage::Forces);

        joints.apply(states, Pass::warm, step);
        solveContacts(Pass::warm, round);
        notify(observer, StepStage::WarmStart);

        joints.apply(states, Pass::push, step);
        solveContacts(Pass::push, round);
        applySupports(list, supports, states, data, up);
        notify(observer, StepStage::Normals);

        if (wide) {
            wide->move(states, data, step.h, maxSpin, round);
        } else {
            round.move(data.size(), [&](size_t begin, size_t end) {
                for (size_t i = begin; i < end; ++i)
                    if (data[i].moving && !data[i].island) integratePosition(states[i], step.h, maxSpin);
            });
        }
        notify(observer, StepStage::Motion);

        joints.follow(bodies, states);
        for (int i = 0; i < step.relaxIterations; ++i) {
            joints.apply(states, Pass::relax, step);
            solveContacts(Pass::relax, round);
        }
        notify(observer, StepStage::Friction);
    }

    // Группа островов целиком одним потоком: все n подшагов подряд, тот же порядок, что у общего подшага,
    // но без стадий между подшагами — у малых островов их синхронизация дороже счёта (Islands.h).
    void solveIslandGroup(size_t k, const std::vector<Body>& bodies, float maxSpin, int n)
    {
        const IslandJob& job = schedule.islands[k];
        const size_t firstBody = k ? schedule.islands[k - 1].bodyEnd : 0;
        const size_t firstBatch = k ? schedule.islands[k - 1].batchEnd : schedule.sharedBatches;
        const auto eachBody = [&](const auto& act) {
            for (size_t i = firstBody; i < job.bodyEnd; ++i) act(size_t(schedule.islandBodies[i]));
        };
        const auto solveBatches = [&](Pass pass) { wide->solveRange(list, states, step, pass, firstBatch, job.batchEnd); };
        for (int s = 0; s < n; ++s) {
            eachBody([&](size_t b) {
                if (data[b].dynamic) integrateVelocity(states[b], data[b], bodies[b], step.h);
            });
            solveBatches(Pass::warm);
            solveBatches(Pass::push);
            eachBody([&](size_t b) { integratePosition(states[b], step.h, maxSpin); });
            for (int i = 0; i < step.relaxIterations; ++i) solveBatches(Pass::relax);
        }
        if (list.bounce)
            for (int i = 0; i < 2; ++i) solveBatches(Pass::bounce);
    }

    void solveContacts(Pass pass, ColorPass& round)
    {
        if (wide) {
            wide->run(list, states, step, pass, round);
            return;
        }
        round.contacts(pass, schedule.scalarStages, schedule.scalarOrder.size(), [&](size_t begin, size_t end) {
            for (size_t i = begin; i < end; ++i) scalarPass(list.scalar[size_t(schedule.scalarOrder[i])], states, step, pass);
        });
    }

    // Непрерывное столкновение укорачивает путь быстрого тела, затем итог кадра — в Body.
    // CCD читает позу своего тела и неизменяемые прокси соседей; фильтры, массы и заданные скорости publish не меняет.
    void finish(ShapePairSearch& geometry, std::vector<Body>& bodies, Vector3 gravity, Real dt)
    {
        StepArray<Vector3> moves(bodies.size()); // до укорочения путей: задания читают сдвиги соседей
        for (size_t i = 0; i < bodies.size(); ++i) if (data[i].moving) moves[i] = real(states[i].deltaPosition);
        StepArray<std::pair<int,int>> touching(list.contacts.size());
        for (size_t i = 0; i < touching.size(); ++i) touching[i] = std::minmax(list.contacts[i].a, list.contacts[i].b);
        std::sort(touching.begin(), touching.end());
        const MovingObstacles moving{moves.data(), touching.data(), touching.size()};
        ColorPass{list.task}.run(FrameStage::finalize, bodies.size(), kParallelBodies, 32, [&](size_t begin, size_t end) {
            for (size_t i = begin; i < end; ++i) {
                if (!data[i].moving) continue;
                BodyState& state = states[i];
                const auto turn = state.deltaRotation;
                const Real fraction = data[i].dynamic ? geometry.finishMotion(int(i), bodies, real(state.deltaPosition),
                                                                              {turn.w, turn.v.x, turn.v.y, turn.v.z},
                                                                              real(state.v), real(state.w), dt, moving)
                                                      : 1;
                if (fraction < 1) restrictMotion(state, float(fraction), float(dt) * narrow(gravity));
                publish(bodies[i], state);
                if (list.task) geometry.markMotion(int(i), bodies[i]);
            }
        });
    }
};

} // namespace
} // namespace kp::boxstep

namespace kp {

void BoxStep::run(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt, const SoftStep& soft,
                  std::vector<ContactPair>& pairs, const StageObserver& observer)
{
    if (!(dt > 0)) return;
    StageObserver watch;
    if (observer) {
        watch = [&](StepStage stage) {
            if (stage == StepStage::Pairs) observe(pairs);
            observer(stage);
        };
    }
    runFrame(bodies, joints, gravity, dt, soft, pairs, watch);
    observe(pairs);
}

namespace {
// Состояния тел кадра видны приборам (BoxStep::live), пока кадр жив.
struct LiveStates {
    const boxstep::BodyState*& states;
    size_t& count;
    LiveStates(const boxstep::BodyState*& to, size_t& size, const StepArray<boxstep::BodyState>& from) : states(to), count(size)
    {
        states = from.data(), count = from.size();
    }
    ~LiveStates() { states = nullptr, count = 0; }
};
} // namespace

void BoxStep::runFrame(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt, const SoftStep& soft,
                       std::vector<ContactPair>& pairs, const StageObserver& observer)
{
    using namespace boxstep;
    if (!(dt > 0)) return;
    const int n = std::max(1, soft.substeps);
    const float h = float(dt) / float(n);
    const auto solveFrame = [&](ColorPass round) {
        const ScopedFloatControl floatMode(FloatControl::read().flush());
        const StageObserver watch = floatMode.external(observer);
        Frame frame(bodies, gravity, soft, h, watch, m_schedule, round);
        const LiveStates live(m_live, m_liveCount, frame.states);
        JointRows jointRows(joints, bodies, frame.data, m_jointImpulses);
        prepare(frame.list, pairs, bodies, frame.data, frame.states, m_last, m_next, frame.step, m_gaps, 1);
        // Острова — только у широкого решателя, без сочленений и опор: их проходы идут по всем телам сразу.
        updateSchedule(m_schedule, frame.list, frame.data, m_last, frame.planSupports(soft) && cpuHasAvx2() && joints.empty() && soft.islands);
        const bool shared = frame.buildSolver(cpuHasAvx2(), float(dt));
        m_wideContacts = frame.wide ? frame.wide->wideContacts() : 0;
        notify(watch, StepStage::Contacts);
        frame.advance(bodies, jointRows, 0.25f * float(kPi) / float(dt), n, shared, round); // поворот за кадр не больше π/4
        jointRows.store();
        if (frame.wide) frame.wide->finish(frame.list);
        store(frame.list, m_last);
        frame.finish(m_geometry, bodies, gravity, dt);
    };

    // Пул создаём до FTZ. При первом поиске число площадок ещё неизвестно.
    const bool parallel = pooled(bodies.size(), kParallelBodies) || m_geometry.parallelSearch();
    const auto searchThenSolve = [&](ColorPass round) {
        m_gaps.begin(bodies, m_last.size());
        m_geometry.collect(bodies, joints, m_last, soft.edgeSlop, pairs, &m_empty, &m_gaps, round.task);
        notify(observer, StepStage::Pairs);
        if (!parallel && pooled(pairs.size(), kFirstColorContacts)) runSolver(solveFrame);
        else solveFrame(round);
    };
    if (parallel) runSolver(searchThenSolve);
    else searchThenSolve({});
    m_started = true;
    notify(observer, StepStage::Memory);
}

void BoxStep::clear() { *this = BoxStep{}; }

bool BoxStep::live(size_t body, LiveBody& out) const
{
    if (!m_live || body >= m_liveCount) return false;
    const boxstep::BodyState& state = m_live[body];
    const auto turn = state.deltaRotation;
    out = {real(state.v), real(state.w), real(state.deltaPosition), Quaternion{Real(turn.w), Real(turn.v.x), Real(turn.v.y), Real(turn.v.z)}};
    return true;
}

} // namespace kp
