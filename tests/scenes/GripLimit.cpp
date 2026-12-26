// Две губки держат куб трением ровно на пределе 2 μ N: нагрузка чуть меньше — стоит, чуть больше — скользит по формуле.
#include "GripLimit.hpp"
#include "GripIslands.hpp"
#include "world/World.hpp"
#include "world/WorldJoints.hpp"
#include <cstdio>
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
        for (auto jaw : {m_left, m_right}) kp::addSlider(m_world, m_base, jaw, m_world.body(jaw).position, {1, 0, 0});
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
        return {m_world.body(m_cube).position.y - (left.position.y + right.position.y) / 2, left.linearMomentum.x,
                right.linearMomentum.x};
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

} // namespace

int main(int argc, char** argv) {
    const std::string_view mode = argc == 2 ? argv[1] : "";
    const auto clamp = [] { return Rig(1, {0.5, 10, 10}, true); };
    if (mode == "islands")
        return grip::checkIslandIndependence(
            clamp, {{"alone", 0, 0}, {"separated", 50, 10}, {"touch-right", 50, 0}, {"touch-left", -50, 0}});
    if (mode == "island-joints")
        return grip::checkIslandIndependence(clamp, {{"alone", 0, 0},
                                                     {"static-static", 50, 0, grip::Support::weld},
                                                     {"soft-shared-anchor", 50, 0, grip::Support::spring}});
    if (mode != "exact" && mode != "realtime32") {
        std::fputs("grip-limit exact|realtime32|islands|island-joints\n", stderr);
        return 2;
    }
    grip::header();
    const int substeps = mode == "exact" ? 0 : 32; // 0 — точный шаг
    return grip::sweep(argv[1], [&](grip::Load load) { return Rig(substeps, load); }) ? 0 : 1;
}
