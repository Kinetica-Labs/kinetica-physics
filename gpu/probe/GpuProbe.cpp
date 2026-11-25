// gpu-probe — этапы Э0, Э1 и G1 плана research/gpu.md (G1 — BoundsProbe.cpp).
//   Э0: цена запуска ядра, операции double и float в секунду, обмен с картой.
//   Э1: сдвиг тел быстрого шага (step_motion::advanceBody) на карте и на CPU — ответ сравнивается побайтно
//       на телах стандартных сцен после 30 кадров и на случайных телах; время одного ядра CPU и карты.
// Проверка «да»: различий 0. Код выхода 1 — различия есть.

#include "Device.h"
#include "Timing.h"
#include "kernels/Hulls.h"

#include <collision/broadphase/Bounds.h>
#include <collision/narrowphase/GjkCore.h>
#include <collision/shapes/Support.h>
#include <dynamics/time_stepping/StepKinematics.h>
#include "../../examples/scenes/StandardScenes.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <functional>

extern const char kKernelsPtx[];
namespace kp::gpu {
int probeBounds(const Device& device);
int probeGjk(const Device& device);
int probeFloat();
int probeHulls(const Device& device);
}

using namespace kp;
using step_motion::Pose;
using Clock = std::chrono::steady_clock;

namespace {

using gpu::fastest;

void probeLaunch(const gpu::Device& device) {
    const gpu::Function empty = device.function("empty");
    void* none[] = {nullptr};
    const double roundTrip = fastest(200, [&] { device.launch(empty, 1, none), device.synchronize(); });
    const double queued = fastest(5, [&] { for (int k = 0; k < 1000; ++k) device.launch(empty, 1, none); device.synchronize(); }) / 1000;
    std::printf("запуск ядра с ожиданием         %8.2f мкс\n", roundTrip);
    std::printf("запуск ядра в очереди из 1000   %8.2f мкс\n", queued);
}

// Операций в секунду на карте: восемь цепочек умножения и сложения на нить, rounds раз.
template <class T> double deviceRate(const gpu::Device& device, const char* kernelName, int rounds) {
    const int threads = device.multiprocessors() * 2048;
    gpu::DeviceArray<T> out(device, size_t(threads));
    T a = T(0.999999), b = T(1e-6);
    void* arguments[] = {out.argument(), &rounds, &a, &b};
    const gpu::Function kernel = device.function(kernelName);
    const double micro = fastest(5, [&] { device.launch(kernel, threads, arguments, 256), device.synchronize(); });
    return double(threads) * rounds * 16 / micro / 1e3; // млрд операций в секунду
}

// То же на одном ядре CPU: восемь независимых цепочек, как на карте.
double hostRate(int rounds) {
    volatile double sink = 0;
    const double micro = fastest(5, [&] {
        double x[8] = {1, 2, 3, 4, 5, 6, 7, 8};
        for (int r = 0; r < rounds; ++r)
            for (double& value : x) value = value * 0.999999 + 1e-6;
        sink = x[0] + x[1] + x[2] + x[3] + x[4] + x[5] + x[6] + x[7];
    });
    return double(rounds) * 16 / micro / 1e3;
}

void probeArithmetic(const gpu::Device& device) {
    std::printf("double, карта                   %8.1f млрд оп/с\n", deviceRate<double>(device, "multiplyAdd64", 2000));
    std::printf("float, карта                    %8.1f млрд оп/с\n", deviceRate<float>(device, "multiplyAdd32", 64000));
    std::printf("double, одно ядро CPU           %8.2f млрд оп/с\n", hostRate(20000000));
}

// Раскладка структур на карте и на CPU обязана совпасть: копирование идёт байт в байт.
bool sameLayout(const gpu::Device& device) {
    gpu::DeviceArray<int> sizes(device, 8);
    void* arguments[] = {sizes.argument()};
    device.launch(device.function("layout"), 1, arguments), device.synchronize();
    std::vector<int> got;
    sizes.download(got);
    const int expected[] = {int(sizeof(MotionState)), int(sizeof(SolverBody)), int(sizeof(Pose)), int(sizeof(ShapeData)), int(sizeof(Bounds)), int(sizeof(ClosestPoints)),
                            int(sizeof(HullFace)), int(sizeof(gpu::HullContact))};
    std::printf("раскладка MotionState %d/%d, SolverBody %d/%d, Pose %d/%d, ShapeData %d/%d, Bounds %d/%d, ClosestPoints %d/%d, HullFace %d/%d, HullContact %d/%d байт "
                "(карта/CPU)\n", got[0], expected[0], got[1], expected[1], got[2], expected[2], got[3], expected[3], got[4], expected[4], got[5], expected[5], got[6],
                expected[6], got[7], expected[7]);
    return std::equal(got.begin(), got.end(), expected);
}

// Входы подшага: состояние тела, его скорости в решателе и поза начала кадра.
struct MotionInput {
    std::vector<MotionState> bodies;
    std::vector<SolverBody> states;
    std::vector<Pose> origin;

    void add(const MotionState& body, const Pose& start) {
        SolverBody s;
        s.inverseMass = body.mass.inverseMass, s.v = body.linearVelocity(), s.w = body.angularVelocity();
        s.inverseInertia = inverseInertiaInWorld(body);
        bodies.push_back(body), states.push_back(s), origin.push_back(start);
    }
};

// Тела всех стандартных сцен после 30 кадров быстрого шага: шары, многогранники, составные, движимые.
MotionInput sceneBodies() {
    MotionInput input;
    for (const StandardScene& scene : standardScenes()) {
        World world = scene.build();
        world.realtime = true;
        std::vector<Pose> start;
        for (const Body& body : world.bodies()) start.push_back({body.position, body.angularMomentum, body.orientation});
        for (int frame = 0; frame < 30; ++frame) {
            if (scene.control) scene.control(world, frame / 60.0);
            world.step(1 / 60.0);
        }
        for (size_t i = 0; i < world.bodies().size(); ++i) input.add(world.bodies()[i], start[i]);
    }
    return input;
}

// Генератор splitmix64 с постоянным зерном: числа одни и те же на любой машине.
struct Random {
    std::uint64_t state = 0x9E3779B97F4A7C15ull;
    double unit() {
        std::uint64_t z = (state += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull, z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return double((z ^ (z >> 31)) >> 11) / double(1ull << 53);
    }
    double between(double low, double high) { return low + (high - low) * unit(); }
    Vector3 vector(double size) { return {between(-size, size), between(-size, size), between(-size, size)}; }
};

// Случайные тела: несимметричные и круглые, быстро вращающиеся, неподвижные и движимые извне.
MotionInput randomBodies(int count) {
    MotionInput input;
    Random random;
    for (int i = 0; i < count; ++i) {
        MotionState body;
        body.position = random.vector(10);
        body.orientation = Quaternion{random.between(-1, 1), random.between(-1, 1), random.between(-1, 1), random.between(-1, 1)}.unit();
        if (i % 20 != 0) {
            const double inertia = random.between(0.1, 100);
            body.mass.inverseMass = random.between(0.1, 10);
            body.mass.inverseInertia = i % 3 == 0 ? Vector3{inertia, inertia, inertia} : Vector3{inertia, random.between(0.1, 100), random.between(0.1, 100)};
            body.linearMomentum = random.vector(10), body.angularMomentum = random.vector(i % 7 == 0 ? 100 : 1);
        } else if (i % 40 == 0) {
            body.drivenVelocity = random.vector(2), body.drivenSpin = random.vector(3);
        }
        input.add(body, {body.position + random.vector(0.01), body.angularMomentum, body.orientation});
    }
    return input;
}

// Различий в байтах между ответами CPU и карты; первое печатается.
int differences(const MotionInput& cpu, const MotionInput& gpu) {
    int count = 0;
    for (size_t i = 0; i < cpu.bodies.size(); ++i) {
        const bool same = std::memcmp(&cpu.bodies[i], &gpu.bodies[i], sizeof(MotionState)) == 0 && std::memcmp(&cpu.states[i], &gpu.states[i], sizeof(SolverBody)) == 0;
        if (!same && count++ == 0)
            std::printf("  первое различие: тело %zu, x CPU %.17g карта %.17g, q.w CPU %.17g карта %.17g\n", i, cpu.bodies[i].position.x, gpu.bodies[i].position.x,
                        cpu.bodies[i].orientation.w, gpu.bodies[i].orientation.w);
    }
    return count;
}

// Сдвиг тел на CPU (одно ядро) и на карте; ответы сравниваются, время — наименьшее из прогонов.
int probeMotion(const gpu::Device& device, const MotionInput& input, const char* title) {
    Real h = 1 / 240.0;
    int count = int(input.bodies.size());
    MotionInput cpu = input, gpu = input;
    const double hostMicro = fastest(5, [&] {
        cpu = input;
        for (int i = 0; i < count; ++i) step_motion::advanceBody(cpu.bodies[size_t(i)], cpu.states[size_t(i)], cpu.origin[size_t(i)], h);
    });
    gpu::DeviceArray<MotionState> bodies(device, input.bodies.size());
    gpu::DeviceArray<SolverBody> states(device, input.states.size());
    gpu::DeviceArray<Pose> origin(device, input.origin.size());
    void* arguments[] = {bodies.argument(), states.argument(), origin.argument(), &count, &h};
    const gpu::Function kernel = device.function("advanceBodies");
    auto upload = [&] { bodies.upload(input.bodies), states.upload(input.states), origin.upload(input.origin); };
    upload();
    const double kernelMicro = fastest(5, [&] { device.launch(kernel, count, arguments), device.synchronize(); });
    const double fullMicro = fastest(5, [&] { upload(), device.launch(kernel, count, arguments), bodies.download(gpu.bodies), states.download(gpu.states); });
    upload(), device.launch(kernel, count, arguments), bodies.download(gpu.bodies), states.download(gpu.states);
    const int differing = differences(cpu, gpu);
    std::printf("%-10s тел %6d: CPU %9.1f мкс, ядро %8.1f мкс, с обменом %8.1f мкс (%zu байт), различий %d\n", title, count, hostMicro, kernelMicro,
                fullMicro, bodies.bytes() * 2 + states.bytes() * 2 + origin.bytes(), differing);
    return differing;
}

} // namespace

int main() {
    try {
        gpu::Device device(kKernelsPtx);
        std::printf("карта: %s, мультипроцессоров %d\n", device.name().c_str(), device.multiprocessors());
        probeLaunch(device);
        probeArithmetic(device);
        if (!sameLayout(device)) return std::puts("раскладка различается: копировать байт в байт нельзя"), 1;
        int differing = probeMotion(device, sceneBodies(), "сцены");
        for (int count : {1015, 100000}) differing += probeMotion(device, randomBodies(count), "случайные");
        std::printf("Э1: %s\n", differing == 0 ? "да — сдвиг тел на карте бит в бит как на CPU" : "нет — ответы различаются");
        differing += gpu::probeBounds(device);
        differing += gpu::probeGjk(device);
        differing += gpu::probeFloat();
        differing += gpu::probeHulls(device);
        return differing != 0;
    } catch (const std::exception& error) {
        std::printf("отказ: %s\n", error.what());
        return 2;
    }
}
