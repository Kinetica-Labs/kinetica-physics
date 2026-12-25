#pragma once
// Стенд сверок массового режима (gpu-bodies, gpu-sleep): сцена из кубов с ребром 0,2 м (масса 8 кг) на полу, трение 0,6, кадр
// 1/60 с. Тела движка, из них ведомые (led), сочленения; после start() — система и её тела. Включается в одну единицу сборки
// программы-сверки.

#include "CubeBodies.h"
#include "CubeSystem.h"
#include "../../tests/Check.h"

#include <cstdio>
#include <functional>
#include <memory>
#include <vector>

namespace {

constexpr double kMass = 8, kGravity = 9.81, kFriction = 0.6;

kp::Vector3 vectorOf(const float v[3]) { return {v[0], v[1], v[2]}; }
kp::Quaternion turnOf(const float q[4]) { return {q[0], q[1], q[2], q[3]}; }

struct Rig {
    std::vector<kp::Body> bodies;
    std::vector<int> led;
    kp::JointSet joints;
    kp::gpu::CubeSystem::Settings settings;
    std::unique_ptr<kp::gpu::CubeSystem> cubes;

    explicit Rig(bool gravity) { settings.gravity[1] = gravity ? -float(kGravity) : 0; }
    int add(kp::Body body) { return body.friction = kFriction, bodies.push_back(body), int(bodies.size()) - 1; }
    int cube(kp::Vector3 at) { return add(kp::Body::box({0.1, 0.1, 0.1}, 1000, at)); }
    int floor() { return add(kp::Body::box({5, 0.5, 5}, 0, {0, -0.5, 0})); } // верх пола — y = 0
    int ledBox(kp::Vector3 half, kp::Vector3 at) { return led.push_back(add(kp::Body::box(half, 0, at))), led.back(); }
    kp::gpu::CubeBodies& start() { return cubes = std::make_unique<kp::gpu::CubeSystem>(bodies, settings, joints, led), cubes->bodies(); }
    void run(int frames, const std::function<void()>& before = nullptr) {
        for (int frame = 0; frame < frames; ++frame) {
            if (before) before();
            cubes->step(1.0f / 60);
        }
    }
    const kp::gpu::CubeSystem::State& state(int body) const { return cubes->bodies().states()[size_t(body)]; }
    kp::Vector3 position(int body) const { return vectorOf(state(body).position); }
    kp::Vector3 velocity(int body) const { return vectorOf(state(body).velocity); }
    kp::Vector3 spin(int body) const { return vectorOf(state(body).spin); }
    kp::Quaternion orientation(int body) const { return turnOf(state(body).orientation); }
};

void expect(const char* what, double value, double exact, double tolerance) {
    std::printf("  %-74s %12.7f   точно %10.7f ± %g\n", what, value, exact, tolerance);
    CHECK_NEAR(value, exact, tolerance);
}

} // namespace
