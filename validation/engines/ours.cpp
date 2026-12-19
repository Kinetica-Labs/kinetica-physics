// Наш движок на общих сценах (common.h).
//
//   compare-ours [realtime ПОДШАГОВ | exact] [sleep] [--shock-on|--shock-off] [--hertz=Гц] [--updates=N] [--recycle=м] [--sleep-speed=м/с]
//   realtime 32 --box3d — решатель сравнения в float, 240 Гц контакты и 480 Гц сочленения.
//   --direct-rows=N, --recheck=м, --relax=N, --anchor=рад, --impacts=N — SoftStep::directContactRows, recheckDepth, relaxIterations, anchorTurn и
//   impactSweeps; KP_FRAME_STAGES=файл — время стадий шага по кадрам
//   --hertz — частота контакта быстрого шага (World::soft.contactHertz; у окна редактора 240 при 32 подшагах); --updates — поисков
//   точек за кадр (soft.contactUpdates, 4); --recycle — допуск переноса площадки за телами (soft.recycleDistance, 1 мм);
//   --sleep-speed — порог сна при sleep (World::sleepSpeed; по умолчанию 0,05 м/с, как у Box3D; у мира — 10⁻⁴)
//   KP_THREADS=1 — число потоков пула: Box3D в сравнении считает одним потоком; KP_OVERLAP=1 — ещё и наибольшая глубина
//   перекрытия тел по кадрам (overlapDepth; время кадра тогда не в счёт)
//   KP_STEP_DETAIL=файл вместе с KP_FRAME_STAGES — доиск/проверка (мс), пробные/принятые сдвиги, глубина (мм) и ключ пары.
//   KP_WATCH_PAIR=a,b,partA,partB и KP_PAIR_LOG=файл — зазоры пары при обновлении и после каждого принятого подшага.
#include "bodies.h"
#include "stress/Stress1000.h"
#include <physics.h>
#include <collision/PairFinder.h>
#include <math/WorkerPool.h>

#include <array>
#include <chrono>
#include <cstdlib>
#include <optional>
#include <stdexcept>

using namespace kp;

#ifdef KP_BOX_CONTACT_PROBE
#include "KineticaContactProbe.h"
#endif
#ifdef KP_MATCH_REFERENCE_HULLS
#include "ReferenceHulls.h"
#endif

namespace {

// KP_FRAME_STAGES=файл: строка на кадр — время стадий шага (StepStage, мс; время с прошлой стадии идёт на счёт наступившей),
// затем пары с точками и точки контакта после кадра. Из неё видно, из чего состоят дорогие кадры.
struct StageLog : StepObserver {
    std::FILE* file = nullptr;
    std::FILE* detail = nullptr;
    std::FILE* watch = nullptr;
    std::FILE* packing = nullptr;
    std::vector<PairFinder::Key> previousEmpty, currentEmpty;
    std::array<int, 4> watched{};
    int frame = -1;
    std::array<double, size_t(StepStage::Memory) + 1> spent{};
    double discover = 0, missed = 0;
    int trials = 0, accepted = 0;
    StepStage previous = StepStage::Memory;
    std::chrono::steady_clock::time_point last;
    static std::FILE* output(const char* name) {
        const char* path = std::getenv(name);
        if (!path) return nullptr;
        if (auto* stream = std::fopen(path, "w")) return stream;
        throw std::runtime_error(std::string("Cannot open ") + path);
    }
    void attach(World& world) {
        file = output("KP_FRAME_STAGES"), detail = output("KP_STEP_DETAIL"), watch = output("KP_PAIR_LOG");
        const char* key = std::getenv("KP_WATCH_PAIR");
        packing=output("KP_BOX_COUNTS");
        if ((!file && (detail || watch || key || packing)) || (packing && !world.box3d)) throw std::runtime_error("step observer options require the matching mode and KP_FRAME_STAGES");
        if (packing) std::fputs("frame,patches,rows,wide_patches,scalar_patches,recycled,empty,empty_again,empty_then_points,recycled_empty,reused_schedule,world_points_ms\n",packing);
        if (watch || key) {
            char extra;
            if (!watch || !key || std::sscanf(key, "%d,%d,%d,%d%c", &watched[0], &watched[1], &watched[2], &watched[3], &extra) != 4)
                throw std::runtime_error("Expected KP_PAIR_LOG and KP_WATCH_PAIR=a,b,partA,partB");
            for (size_t i = 0; i < 2; ++i) {
                const auto& b = world.bodies().at(size_t(watched[i]));
                if (watched[i+2] < 0 || watched[i+2] >= b.partCount() || !b.part(watched[i+2]).shape) throw std::out_of_range("KP_WATCH_PAIR part");
            }
        }
        if (file) world.observer = this;
    }
    ~StageLog() override {
        if (file) std::fclose(file);
        if (detail) std::fclose(detail);
        if (watch) std::fclose(watch);
        if (packing) std::fclose(packing);
    }
    void tracePair(const World& world, StepStage stage) {
        const auto& bodies = world.bodies();
        const Body a = bodies.at(size_t(watched[0])).part(watched[2]), b = bodies.at(size_t(watched[1])).part(watched[3]);
        const auto fresh = examinePair(a, b, {}, 0);
        int count = -1;
        double gap = 0, along = 0;
        for (const auto& p : contactPairs(world)) {
            if (std::array<int, 4>{p.a, p.b, p.partA, p.partB} != watched) continue;
            count = p.manifold.count;
            if (count == 0) break;
            gap = p.manifold.points[0].separation;
            for (int k = 1; k < count; ++k) gap = std::min(gap, p.manifold.points[size_t(k)].separation);
            along = gapAlong(a, b, p.manifold.normal);
            break;
        }
        std::fprintf(watch, "%d %d %d %d %d %.8f %.8f %.8f\n", frame, int(stage), trials, count, fresh ? fresh->manifold.count : 0,
                     1000 * gap, 1000 * along, 1000 * overlapDepth(a, b));
    }
    void after(StepStage stage, const World& world) override {
        const auto now = std::chrono::steady_clock::now();
        const double ms = std::chrono::duration<double, std::milli>(now - last).count();
        spent[size_t(stage)] += ms, last = now;
        if (stage == StepStage::Recheck) (previous == StepStage::Motion ? missed : discover) += ms;
        trials += stage == StepStage::Motion;
        accepted += stage == StepStage::Friction;
        previous = stage;
        if (watch && (stage == StepStage::Pairs || stage == StepStage::Friction)) tracePair(world, stage);
    }
    void start() { ++frame, spent.fill(0), discover = missed = 0, trials = accepted = 0, last = std::chrono::steady_clock::now(); }
    void writePacking(const World& world) {
        const auto& step=boxStep(world);
        const int patches=step.solvedContacts(), rows=step.solvedPoints();
        int recycled=0, again=0, nowWithPoints=0;
        size_t cursor=0;
        currentEmpty.clear();
        const auto start=std::chrono::steady_clock::now();
        const auto& pairs=contactPairs(world);
        const double worldPointsMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
        for (const auto& p:pairs) {
            const PairFinder::Key key{p.a,p.b,p.partA,p.partB};
            while (cursor<previousEmpty.size() && previousEmpty[cursor]<key) ++cursor;
            const bool wasEmpty=cursor<previousEmpty.size() && previousEmpty[cursor]==key;
            if (p.manifold.count==0) { currentEmpty.push_back(key); again+=wasEmpty; }
            else { recycled+=p.recycledIndex>=0; nowWithPoints+=wasEmpty; }
        }
        previousEmpty.swap(currentEmpty);
        const int wide = step.wideContacts();
        std::fprintf(packing,"%d,%d,%d,%d,%d,%d,%zu,%d,%d,%d,%d,%.6f\n",frame,patches,rows,wide,patches-wide,recycled,
                     previousEmpty.size(),again,nowWithPoints,step.recycledEmpty(),int(step.reusedSchedule()),worldPointsMs);
    }
    void finish(const World& world) {
        if (packing) writePacking(world);
        int pairs = 0, points = 0;
        double depth = 0;
        std::array<int, 4> key{-1, -1, -1, -1};
        for (const ContactPair& pair : PairFinder(world.bodies(), world.gravity).pairs(0)) {
            if (pair.inContact()) ++pairs, points += pair.manifold.count;
            if (!detail) continue;
            const auto& bodies = world.bodies();
            const double d = overlapDepth(bodies[size_t(pair.a)].part(pair.partA), bodies[size_t(pair.b)].part(pair.partB));
            if (d > depth) depth = d, key = {pair.a, pair.b, pair.partA, pair.partB};
        }
        for (double ms : spent) std::fprintf(file, "%.4f ", ms);
        std::fprintf(file, "%d %d\n", pairs, points);
        if (detail) std::fprintf(detail, "%.4f %.4f %d %d %.8f %d %d %d %d\n", discover, missed, trials, accepted, 1000 * depth, key[0], key[1], key[2], key[3]);
    }
};

} // namespace

int main(int argc, char** argv) {
    const std::string mode = argc > 1 ? argv[1] : "realtime";
    const int substeps = argc > 2 ? std::atoi(argv[2]) : 8;
    bool box3d = false, sleep = false, support = World::kDefaultShockPropagation;
    std::optional<Real> hertz;
    Real recycle = SoftStep{}.recycleDistance;
    int updates = SoftStep{}.contactUpdates, directRows = SoftStep{}.directContactRows;
    Real recheck = SoftStep{}.recheckDepth;
    int relax = SoftStep{}.relaxIterations;
    Real anchor = SoftStep{}.anchorTurn;
    int impacts = SoftStep{}.impactSweeps;
    Real sleepSpeed = Real(0.05); // порог окна, как у Box3D
    for (int i = mode == "exact" ? 2 : 3; i < argc; ++i) {
        const std::string option = argv[i];
        if (option == "--box3d" && mode == "realtime") box3d = true;
        else if (option == "sleep") sleep = true;
        else if (option == "--shock-on") support = true;
        else if (option == "--shock-off") support = false;
        else if (option.rfind("--hertz=", 0) == 0) hertz = Real(std::atof(option.c_str() + 8));
        else if (option.rfind("--updates=", 0) == 0) updates = std::atoi(option.c_str() + 10);
        else if (option.rfind("--recycle=", 0) == 0) recycle = Real(std::atof(option.c_str() + 10));
        else if (option.rfind("--sleep-speed=", 0) == 0) sleepSpeed = Real(std::atof(option.c_str() + 14));
        else if (option.rfind("--direct-rows=", 0) == 0) directRows = std::atoi(option.c_str() + 14);
        else if (option.rfind("--recheck=", 0) == 0) recheck = Real(std::atof(option.c_str() + 10));
        else if (option.rfind("--relax=", 0) == 0) relax = std::atoi(option.c_str() + 8);
        else if (option.rfind("--anchor=", 0) == 0) anchor = Real(std::atof(option.c_str() + 9));
        else if (option.rfind("--impacts=", 0) == 0) impacts = std::atoi(option.c_str() + 10);
        else { std::fprintf(stderr, "unknown option: %s\n", argv[i]); return 2; }
    }
    if (const char* threads = std::getenv("KP_THREADS")) WorkerPool::shared().resize(std::atoi(threads));
    const std::string engine = mode == "exact" ? "kinetica exact" : "kinetica realtime " + std::to_string(substeps) + (box3d ? " --box3d" : "") + (sleep ? " sleep" : "");
    const bool stressRun = stress::requested();
    if (stressRun) stress::require(mode == "realtime" && substeps == 1 && !sleep, "stress requires realtime 1, sleep off");
    stress::compareOrStress(engine, [&](const SceneSpec& s, const Play& play) {
        World world;
        world.realtime = mode == "realtime";
        world.box3d = box3d;
        world.gravity = {0, Real(-gravity()), 0};
        world.shockPropagation = support;
        world.soft.substeps = substeps, world.soft.contactHertz = hertz.value_or(box3d ? Real(240) : world.soft.contactHertz);
        world.soft.contactUpdates = updates, world.soft.recycleDistance = recycle;
        world.soft.directContactRows = directRows, world.soft.recheckDepth = recheck, world.soft.relaxIterations = relax;
        world.soft.anchorTurn = anchor, world.soft.impactSweeps = impacts;
        if (stressRun) {
            world.soft.contactUpdates = 1;
            world.soft.coupledFriction = world.soft.reuseEquilibrium = true;
        }
        if (box3d) world.soft.jointHertz = 480;
        world.maxSegments = 64;
        world.sleeping = sleep, world.sleepSpeed = sleepSpeed;
        BodyMaker make;
#ifdef KP_MATCH_REFERENCE_HULLS
        ReferenceHulls referenceHulls;
#endif
        std::vector<Transform> sceneOrigins;
        for (const BoxSpec& b : s.boxes) {
#ifdef KP_MATCH_REFERENCE_HULLS
            const BoxSpec realized=referenceHulls.realized(b);
            Body body=make(realized);
            std::fprintf(stderr,"geometry body=%zu mass_kg=%.12g\n",sceneOrigins.size(),body.isStatic()?0.0:1.0/body.mass.inverseMass);
#else
            Body body = make(b);
#endif
            if (b.density != 0) body.linearMomentum = (1 / body.mass.inverseMass) * Vector3{b.velocity.x, b.velocity.y, b.velocity.z};
            else body.drivenVelocity = {b.velocity.x, b.velocity.y, b.velocity.z};
            if (box3d) {
                const Quaternion original{b.turn.w, b.turn.x, b.turn.y, b.turn.z};
                const Vector3 origin{b.at.x, b.at.y, b.at.z};
                sceneOrigins.push_back({body.orientation.rotateInverse(origin-body.position), body.orientation.conjugate()*original});
            }
            world.addBody(body);
        }
        for (const JointSpec& j : s.joints) {
            const Vector3 at{j.anchor.x, j.anchor.y, j.anchor.z}, axis{j.axis.x, j.axis.y, j.axis.z};
            if (j.link == Link::Weld) addWeld(world, BodyId(j.a), BodyId(j.b), at);
            else if (j.link == Link::Slider) drive(addSlider(world, BodyId(j.a), BodyId(j.b), at, axis), j);
            else drive(addHinge(world, BodyId(j.a), BodyId(j.b), at, axis), j);
        }
        const bool overlaps = std::getenv("KP_OVERLAP") != nullptr;
        StageLog stages;
#ifdef KP_BOX_CONTACT_PROBE
        KineticaContactProbe probe(world);
#endif
        stages.attach(world);
        double deepest = 0, deepSum = 0;
        int frames = 0;
        play([&](double dt) {
            for (const PushSpec& p : s.pushes) {
                Body& body = world.body(BodyId(p.body));
                applyForce(body, {p.force.x, p.force.y, p.force.z}, body.position), applyTorque(body, {p.torque.x, p.torque.y, p.torque.z});
            }
            if (stages.file) stages.start();
#ifdef KP_BOX_CONTACT_PROBE
            probe.begin();
#endif
            world.step(Real(dt));
#ifdef KP_BOX_CONTACT_PROBE
            probe.record();
#endif
            if (stages.file) stages.finish(world);
            if (overlaps) { // наибольшая глубина, на которую тела вошли друг в друга, в этом кадре (время замера тогда не в счёт)
                double frame = 0;
                for (const ContactPair& pair : PairFinder(world.bodies(), world.gravity).pairs(0)) {
                    const Body &a = world.bodies()[size_t(pair.a)], &b = world.bodies()[size_t(pair.b)];
                    frame = std::fmax(frame, double(overlapDepth(a.part(pair.partA), b.part(pair.partB))));
                }
                deepest = std::fmax(deepest, frame), deepSum += frame, ++frames;
            }
            if (stressRun) stress::require(!world.report().stalled && world.report().unfinished == 0, "unfinished Kinetica step");
        }, [&] {
            std::vector<State> st;
            for (size_t i = 0; i < world.bodies().size(); ++i) {
                const Body& b = world.bodies()[i];
                const Vector3 v = b.linearVelocity(), w = b.angularVelocity();
                const Vector3 at=box3d ? b.position+b.orientation.rotate(sceneOrigins[i].position) : b.position;
                const Quaternion turn=box3d ? b.orientation*sceneOrigins[i].orientation : b.orientation;
                st.push_back({{at.x, at.y, at.z}, {turn.w, turn.x, turn.y, turn.z}, {v.x, v.y, v.z}, {w.x, w.y, w.z}, world.asleep(BodyId(int(i)))});
            }
            return st; });
        if (overlaps) std::printf("перекрытие: наибольшее %.2f мм, наибольшее в кадре в среднем %.3f мм\n", 1e3 * deepest, 1e3 * deepSum / std::max(frames, 1));
    });
}
