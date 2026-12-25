// Без аргумента — два штатных режима: точный и основной.
#include "GripLimit.h"
#include "GripIslands.h"
#include <math/WorkerPool.h>
#include <world/World.h>
#include <world/WorldJoints.h>
#include <cstdlib>
#include <string_view>

namespace {
class Rig {
public:
    Rig(int substeps, grip::Load load, bool sharedClock = false) : m_sharedClock(sharedClock) {
        if (substeps > 0) m_world.method = kp::StepMethod::Realtime, m_world.settings.substeps = substeps;
        m_world.gravity = {};
        m_base = m_world.addBody(kp::Body{});
        for (bool right : {false, true}) {
            const auto jaw = right ? grip::rightJaw : grip::leftJaw;
            const auto id = addBox(grip::jawPosition(jaw, load.open), load.friction);
            if (right) m_right = id;
            else m_left = id;
        }
        m_cube = addBox(grip::cube, load.friction);
        for (auto jaw : {m_left, m_right})
            kp::addSlider(m_world, m_base, jaw, m_world.body(jaw).position, {1, 0, 0});
    }
    bool step(double dt, double squeeze, double down) {
        // Прибор передаёт секунды и ньютоны в double. Состояние и шаг мира имеют тип kp::Real.
        const int updates = m_sharedClock ? 8 : 1;
        const kp::Real h = kp::Real(dt / updates);
        const kp::Real jawForce = kp::Real(squeeze), cubeForceY = kp::Real(-down);
        for (int i = 0; i < updates; ++i)
            if (!advance(h, jawForce, cubeForceY)) return false;
        return true;
    }
    bool advance(kp::Real h, kp::Real jawForce, kp::Real cubeForceY) {
        m_world.body(m_left).force.x = jawForce;
        m_world.body(m_right).force.x = -jawForce;
        m_world.body(m_cube).force.y = cubeForceY;
        m_world.step(h);
        return !m_world.report().stalled && m_world.report().unfinished == 0;
    }
    kp::Real cubeMomentumY() const { return m_world.body(m_cube).linearMomentum.y; }
    kp::World& world() { return m_world; } // прибор независимости добавляет тела со своими внешними силами
    kp::BodyId anchor() const { return m_base; }
    grip::Reading read() const {
        const auto &left = m_world.body(m_left), &right = m_world.body(m_right);
        return {m_world.body(m_cube).position.y - (left.position.y + right.position.y) / 2,
                left.linearMomentum.x, right.linearMomentum.x};
    }
private:
    kp::BodyId addBox(grip::Box b, double friction) {
        const kp::Vector3 half{kp::Real(b.halfX), kp::Real(b.halfY), kp::Real(b.halfZ)};
        auto box = kp::Body::box(half, kp::Real(b.density), {kp::Real(b.x), 0, 0});
        box.friction = kp::Real(friction);
        return m_world.addBody(box);
    }
    kp::World m_world;
    bool m_sharedClock;
    kp::BodyId m_base, m_left, m_right, m_cube;
};

// Вверх положительно. Из Δp_y = J_конт − F h восстанавливаем импульс обеих губок.
int traceThreshold(grip::Load load) {
    constexpr kp::Real h = kp::Real(1) / 480;
    Rig rig(1, load, true);
    for (int i = 0; i < 120; ++i)
        if (!rig.advance(h, kp::Real(load.squeeze), 0)) return 1;
    const double start = rig.read().relativeY;
    std::puts("microstep,time_s,relative_drop_mm,cube_vy_m_s,up_contact_Ns,required_Ns");
    for (int i = 1; i <= 120; ++i) {
        const kp::Real before = rig.cubeMomentumY();
        if (!rig.advance(h, kp::Real(load.squeeze), kp::Real(-load.down))) return 1;
        const double after = rig.cubeMomentumY(), required = load.down * h;
        std::printf("%d,%.12g,%.12g,%.12g,%.12g,%.12g\n", i, double(i * h),
                    1000 * (start - rig.read().relativeY), after / grip::cubeMass, after - before + required, required);
    }
    return 0;
}
}

int main(int argc, char** argv) {
    const std::string_view mode = argc == 2 ? argv[1] : "";
    if (argc > 2 || (argc == 2 && mode != "exact" && mode != "realtime" && mode != "realtime32" && mode != "shared8" && mode != "trace" && mode != "islands" && mode != "island-joints")) {
        std::fputs("study-grip-limit [exact|realtime|realtime32|shared8|trace|islands|island-joints]\n", stderr);
        return 2;
    }
    if (const char* threads = std::getenv("KP_THREADS")) kp::WorkerPool::shared().resize(std::atoi(threads));
    if (mode == "trace") return traceThreshold({0.5, 10, 10});
    const auto clamp = [] { return Rig(1, {0.5, 10, 10}, true); };
    if (mode == "islands") return grip::checkIslandIndependence(clamp,
        {{"alone",0,0}, {"separated",50,10}, {"touch-right",50,0}, {"touch-left",-50,0}});
    if (mode == "island-joints") return grip::checkIslandIndependence(clamp,
        {{"alone",0,0}, {"static-static",50,0,grip::Support::weld}, {"soft-shared-anchor",50,0,grip::Support::spring}});
    grip::header();
    bool pass = true;
    if (argc == 1 || mode == "exact")
        pass &= grip::sweep("kinetica-exact", [](grip::Load load) { return Rig(0, load); });
    if (argc == 1 || mode == "realtime")
        pass &= grip::sweep("kinetica-realtime", [](grip::Load load) { return Rig(kp::StepSettings{}.substeps, load); });
    if (mode == "realtime32")
        pass &= grip::sweep("kinetica-realtime32", [](grip::Load load) { return Rig(32, load); });
    if (mode == "shared8") {
        pass &= grip::sweep("kinetica-shared8", [](grip::Load load) { return Rig(1, load, true); });
    }
    return pass ? 0 : 1;
}
