// gpu-spheres — одна сцена в двух режимах движка: N шаров падают решёткой в ящик и ложатся кучей.
//   --backend cuda (по умолчанию) — массовый режим на карте во float (SphereSystem, M1);
//   --backend cpu                 — движок на CPU: World, основной шаг, double, пол и стенки — неподвижные бруски.
// Печатает мс на кадр (кадр 1/60 с), кадров в секунду, наибольшее перекрытие шаров и число шаров с перекрытием больше
// 5 мм, нечисла. Остальные аргументы: число шаров [кадров [подшагов [проходов [ω [масштаб масс [усреднять 0/1 [слоёв
// решётки]]]]]]]; подшаги и проходы — только для cuda. Без числа слоёв решётка — куб, с ним — широкий слой на полу.
// KP_THREADS — потоков пула для cpu.

#include "SphereSystem.h"

#include <math/WorkerPool.h>
#include <world/World.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unordered_map>

using kp::gpu::SphereSystem;

namespace {

struct Scene {
    std::vector<float> positions; // по три числа на шар
    SphereSystem::Settings settings;
    int count = 0;
};

Scene sceneOf(const std::vector<std::string>& args) {
    Scene scene;
    const auto number = [&](size_t k, double fallback) { return args.size() > k ? std::atof(args[k].c_str()) : fallback; };
    scene.count = int(number(0, 1000000));
    SphereSystem::Settings& s = scene.settings;
    s.substeps = int(number(2, s.substeps)), s.iterations = int(number(3, s.iterations)), s.omega = float(number(4, s.omega));
    s.stacking = float(number(5, s.stacking)), s.average = int(number(6, s.average));
    const int layers = int(number(7, std::ceil(std::cbrt(double(scene.count)))));
    const int side = int(std::ceil(std::sqrt(double(scene.count) / layers)));
    const float pitch = 0.11f, half = pitch * float(side) / 2 + 0.5f;
    for (int i = 0; i < scene.count; ++i) {
        const int x = i % side, z = i / side % side, y = i / (side * side);
        const float jitter = 0.001f * float((i * 7919) % 11 - 5);
        scene.positions.insert(scene.positions.end(), {pitch * float(x - side / 2) + jitter, 0.1f + pitch * float(y), pitch * float(z - side / 2) - jitter});
    }
    s.boxLow[0] = s.boxLow[2] = -half, s.boxHigh[0] = s.boxHigh[2] = half;
    s.boxHigh[1] = 0.2f + pitch * float(scene.count / (side * side) + 2);
    return scene;
}

void report(const char* backend, const Scene& scene, int frame, double ms, double total, double worst, double depth, int deep, int broken) {
    std::printf("%s: шаров %d, кадр %d: %.2f мс, среднее %.2f мс (%.1f кадров/с), худший %.2f; перекрытие наибольшее %.1f мм, больше 5 мм у %d шаров, "
                "нечисел %d\n", backend, scene.count, frame, ms, total / frame, 1000 * frame / total, worst, 1000 * depth, deep, broken);
}

int runCuda(const Scene& scene, int frames) {
    SphereSystem spheres(scene.positions, scene.settings);
    double worst = 0, total = 0;
    for (int frame = 1; frame <= frames; ++frame) {
        const auto start = std::chrono::steady_clock::now();
        spheres.step(1.0f / 60), spheres.finish();
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        total += ms, worst = std::max(worst, ms);
        if (frame % 60 != 0) continue;
        int deep = 0, broken = 0;
        const float depth = spheres.deepestOverlap(0.005f, deep, broken);
        report("cuda", scene, frame, ms, total, worst, depth, deep, broken);
    }
    return 0;
}

// Ящик движка на CPU: пол и четыре стенки — неподвижные бруски толщиной 0,5 м по границам ящика сцены.
kp::World worldOf(const Scene& scene) {
    const SphereSystem::Settings& s = scene.settings;
    kp::World world;
    world.method = kp::StepMethod::Realtime;
    const kp::Real half = s.boxHigh[0], height = s.boxHigh[1], wall = kp::Real(0.25);
    world.addBody(kp::Body::box({half + 2 * wall, wall, half + 2 * wall}, 0, {0, -wall, 0}));
    world.addBody(kp::Body::box({wall, height / 2, half}, 0, {half + wall, height / 2, 0}));
    world.addBody(kp::Body::box({wall, height / 2, half}, 0, {-half - wall, height / 2, 0}));
    world.addBody(kp::Body::box({half, height / 2, wall}, 0, {0, height / 2, half + wall}));
    world.addBody(kp::Body::box({half, height / 2, wall}, 0, {0, height / 2, -half - wall}));
    for (int i = 0; i < scene.count; ++i) {
        const float* p = &scene.positions[size_t(3 * i)];
        kp::Body ball = kp::Body::sphere(s.radius, 1000, {p[0], p[1], p[2]});
        ball.linearDamping = s.damping;
        world.addBody(ball);
    }
    return world;
}

// Наибольшее перекрытие шаров и число шаров глубже tolerance — по сетке с ячейкой в диаметр, как на карте.
double deepestOf(const kp::World& world, double radius, double tolerance, int& deep, int& broken) {
    const double cell = 2 * radius;
    std::unordered_map<long long, std::vector<int>> grid;
    const auto key = [&](int x, int y, int z) { return (static_cast<long long>(x) * 73856093) ^ (static_cast<long long>(y) * 19349663) ^ (static_cast<long long>(z) * 83492791); };
    const auto& bodies = world.bodies();
    for (int i = 5; i < int(bodies.size()); ++i) {
        const kp::Vector3 p = bodies[size_t(i)].position;
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) { ++broken; continue; }
        grid[key(int(std::floor(p.x / cell)), int(std::floor(p.y / cell)), int(std::floor(p.z / cell)))].push_back(i);
    }
    double most = 0;
    for (int i = 5; i < int(bodies.size()); ++i) {
        const kp::Vector3 p = bodies[size_t(i)].position;
        const int cx = int(std::floor(p.x / cell)), cy = int(std::floor(p.y / cell)), cz = int(std::floor(p.z / cell));
        double own = 0;
        for (int dz = -1; dz <= 1; ++dz)
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx)
                    if (const auto found = grid.find(key(cx + dx, cy + dy, cz + dz)); found != grid.end())
                        for (int j : found->second)
                            if (j != i) own = std::max(own, 2 * radius - double((p - bodies[size_t(j)].position).length()));
        deep += own > tolerance, most = std::max(most, own);
    }
    return most;
}

int runCpu(const Scene& scene, int frames) {
    if (const char* threads = std::getenv("KP_THREADS")) kp::WorkerPool::shared().resize(std::atoi(threads));
    kp::World world = worldOf(scene);
    double worst = 0, total = 0;
    for (int frame = 1; frame <= frames; ++frame) {
        const auto start = std::chrono::steady_clock::now();
        world.step(kp::Real(1) / 60);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        total += ms, worst = std::max(worst, ms);
        if (frame % 60 != 0) continue;
        int deep = 0, broken = 0;
        const double depth = deepestOf(world, scene.settings.radius, 0.005, deep, broken);
        report("cpu", scene, frame, ms, total, worst, depth, deep, broken);
    }
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    std::string backend = "cuda";
    std::vector<std::string> args;
    for (int k = 1; k < argc; ++k) {
        if (std::strcmp(argv[k], "--backend") == 0 && k + 1 < argc) backend = argv[++k];
        else args.push_back(argv[k]);
    }
    if (backend != "cpu" && backend != "cuda") return std::printf("--backend: cpu или cuda, а не «%s»\n", backend.c_str()), 2;
    const Scene scene = sceneOf(args);
    const int frames = args.size() > 1 ? std::atoi(args[1].c_str()) : 300;
    try {
        return backend == "cuda" ? runCuda(scene, frames) : runCpu(scene, frames);
    } catch (const std::exception& error) {
        std::printf("отказ: %s\n", error.what());
        return 2;
    }
}
