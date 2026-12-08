// Наш движок на общих сценах (common.h).
//
//   compare-ours [realtime ПОДШАГОВ | exact] [sleep] [--shock-on|--shock-off] [--hertz=Гц] [--updates=N] [--recycle=м] [--sleep-speed=м/с]
//   --hertz — частота контакта быстрого шага (World::soft.contactHertz; у окна редактора 240 при 32 подшагах); --updates — поисков
//   точек за кадр (soft.contactUpdates, 4); --recycle — допуск переноса площадки за телами (soft.recycleDistance, 1 мм);
//   --sleep-speed — порог сна при sleep (World::sleepSpeed; по умолчанию 0,05 м/с, как у Box3D; у мира — 10⁻⁴)
//   KP_THREADS=1 — число потоков пула: Box3D в сравнении считает одним потоком
#include "bodies.h"
#include "stress/Stress1000.h"
#include <physics.h>
#include <math/WorkerPool.h>

#include <cstdlib>

using namespace kp;

int main(int argc, char** argv) {
    const std::string mode = argc > 1 ? argv[1] : "realtime";
    const int substeps = argc > 2 ? std::atoi(argv[2]) : 8;
    bool sleep = false, support = World::kDefaultShockPropagation;
    Real hertz = SoftStep{}.contactHertz, recycle = SoftStep{}.recycleDistance;
    int updates = SoftStep{}.contactUpdates;
    Real sleepSpeed = Real(0.05); // порог окна, как у Box3D
    for (int i = mode == "exact" ? 2 : 3; i < argc; ++i) {
        const std::string option = argv[i];
        if (option == "sleep") sleep = true;
        else if (option == "--shock-on") support = true;
        else if (option == "--shock-off") support = false;
        else if (option.rfind("--hertz=", 0) == 0) hertz = Real(std::atof(option.c_str() + 8));
        else if (option.rfind("--updates=", 0) == 0) updates = std::atoi(option.c_str() + 10);
        else if (option.rfind("--recycle=", 0) == 0) recycle = Real(std::atof(option.c_str() + 10));
        else if (option.rfind("--sleep-speed=", 0) == 0) sleepSpeed = Real(std::atof(option.c_str() + 14));
        else { std::fprintf(stderr, "unknown option: %s\n", argv[i]); return 2; }
    }
    if (const char* threads = std::getenv("KP_THREADS")) WorkerPool::shared().resize(std::atoi(threads));
    const std::string engine = mode == "exact" ? "kinetica exact" : "kinetica realtime " + std::to_string(substeps) + (sleep ? " sleep" : "");
    const bool stressRun = stress::requested();
    if (stressRun) stress::require(mode == "realtime" && substeps == 1 && !sleep, "stress requires realtime 1, sleep off");
    stress::compareOrStress(engine, [&](const SceneSpec& s, const Play& play) {
        World world;
        world.realtime = mode == "realtime";
        world.gravity = {0, Real(-gravity()), 0};
        world.shockPropagation = support;
        world.soft.substeps = substeps, world.soft.contactHertz = hertz, world.soft.contactUpdates = updates, world.soft.recycleDistance = recycle;
        if (stressRun) {
            world.soft.contactUpdates = 1;
            world.soft.coupledFriction = world.soft.reuseEquilibrium = true;
        }
        world.maxSegments = 64;
        world.sleeping = sleep, world.sleepSpeed = sleepSpeed;
        BodyMaker make;
        for (const BoxSpec& b : s.boxes) {
            Body body = make(b);
            if (b.density != 0) body.linearMomentum = (1 / body.mass.inverseMass) * Vector3{b.velocity.x, b.velocity.y, b.velocity.z};
            else body.drivenVelocity = {b.velocity.x, b.velocity.y, b.velocity.z};
            world.addBody(body);
        }
        for (const JointSpec& j : s.joints) {
            const Vector3 at{j.anchor.x, j.anchor.y, j.anchor.z}, axis{j.axis.x, j.axis.y, j.axis.z};
            if (j.link == Link::Weld) addWeld(world, BodyId(j.a), BodyId(j.b), at);
            else if (j.link == Link::Slider) drive(addSlider(world, BodyId(j.a), BodyId(j.b), at, axis), j);
            else drive(addHinge(world, BodyId(j.a), BodyId(j.b), at, axis), j);
        }
        play([&](double dt) {
            for (const PushSpec& p : s.pushes) {
                Body& body = world.body(BodyId(p.body));
                applyForce(body, {p.force.x, p.force.y, p.force.z}, body.position), applyTorque(body, {p.torque.x, p.torque.y, p.torque.z});
            }
            world.step(Real(dt));
            if (stressRun) stress::require(!world.report().stalled && world.report().unfinished == 0, "unfinished Kinetica step");
        }, [&] {
            std::vector<State> st;
            for (size_t i = 0; i < world.bodies().size(); ++i) {
                const Body& b = world.bodies()[i];
                const Vector3 v = b.linearVelocity(), w = b.angularVelocity();
                st.push_back({{b.position.x, b.position.y, b.position.z}, {b.orientation.w, b.orientation.x, b.orientation.y, b.orientation.z}, {v.x, v.y, v.z}, {w.x, w.y, w.z}, world.asleep(BodyId(int(i)))});
            }
            return st; });
    });
}
