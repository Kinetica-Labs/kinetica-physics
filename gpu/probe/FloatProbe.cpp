// Тот же GJK (ядро closestPairs), собранный с Real = float (модуль KernelsFloat): время на карте и ошибка против
// closestPoints в double на CPU — на тех же парах, что G2 (PairInputs.h). Сверка не побитовая: float — другой ответ.

#include "Device.h"
#include "ShapeTable.h"
#include "PairInputs.h"
#include "Timing.h"

#include <collision/narrowphase/Gjk.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

extern const char kKernelsFloatPtx[];

namespace kp::gpu {
namespace {

// Раскладка структур модуля KernelsFloat: те же поля, Real = float.
struct ShapeDataF {
    int kind;
    float radius, halfLength, coreRadius, boundingRadius;
    int firstVertex, vertexCount;
};
struct ClosestPointsF {
    float distance, onA[3], onB[3], normal[3];
    bool coresOverlap;
    int iterations;
    bool beyond;
};
constexpr int kMotionReals = 23; // MotionState — 23 числа Real подряд

std::vector<float> narrowMotion(const std::vector<Body>& bodies) {
    static_assert(sizeof(MotionState) == kMotionReals * sizeof(Real), "MotionState — только числа Real");
    std::vector<float> out;
    for (const MotionState& body : bodies) {
        Real values[kMotionReals];
        std::memcpy(values, &body, sizeof(values));
        for (Real value : values) out.push_back(float(value));
    }
    return out;
}

std::vector<ShapeDataF> narrowShapes(const std::vector<ShapeData>& shapes) {
    std::vector<ShapeDataF> out;
    for (const ShapeData& s : shapes)
        out.push_back({int(s.kind), float(s.radius), float(s.halfLength), float(s.coreRadius), float(s.boundingRadius), s.firstVertex, s.vertexCount});
    return out;
}

template <class From> std::vector<float> narrow(const std::vector<From>& values, int width) {
    std::vector<float> out;
    for (const From& value : values) {
        const Real* parts = reinterpret_cast<const Real*>(&value);
        for (int k = 0; k < width; ++k) out.push_back(float(parts[k]));
    }
    return out;
}

bool sameLayout(const Device& device) {
    DeviceArray<int> sizes(device, 6);
    void* arguments[] = {sizes.argument()};
    device.launch(device.function("layout"), 1, arguments), device.synchronize();
    std::vector<int> got;
    sizes.download(got);
    return got[0] == kMotionReals * 4 && got[3] == int(sizeof(ShapeDataF)) && got[5] == int(sizeof(ClosestPointsF));
}

// Ошибка расстояния там, где оба ответа — обычное расстояние; иначе — расхождение признаков.
void report(const char* title, int count, double hostMicro, double kernelMicro, const std::vector<ClosestPoints>& cpu, const std::vector<ClosestPointsF>& gpu) {
    std::vector<double> errors;
    int flags = 0;
    for (size_t k = 0; k < cpu.size(); ++k) {
        if (cpu[k].coresOverlap != gpu[k].coresOverlap || cpu[k].beyond != gpu[k].beyond) ++flags;
        else if (!cpu[k].coresOverlap && !cpu[k].beyond) errors.push_back(std::fabs(double(gpu[k].distance) - double(cpu[k].distance)));
    }
    std::sort(errors.begin(), errors.end());
    const auto at = [&](double q) { return errors.empty() ? 0.0 : errors[size_t(q * double(errors.size() - 1))] * 1e6; };
    std::printf("float %-9s пар %6d: CPU double %9.1f мкс, ядро float %8.1f мкс (×%.1f); ошибка расстояния, мкм: медиана %.3f, 99 %% %.3f, наибольшая "
                "%.3f; признаки разошлись у %d\n", title, count, hostMicro, kernelMicro, hostMicro / kernelMicro, at(0.5), at(0.99), at(1), flags);
}

void probeFloat(const Device& device, const PairInput& input, const char* title) {
    const ShapeTable table = ShapeTable::of(input.bodies);
    int count = int(input.farther.size());
    std::vector<ClosestPoints> cpu(static_cast<size_t>(count));
    const double hostMicro = fastest(3, [&] {
        for (size_t k = 0; k < cpu.size(); ++k) {
            const Body &a = input.bodies[size_t(input.pairs[2 * k])], &b = input.bodies[size_t(input.pairs[2 * k + 1])];
            cpu[k] = closestPoints(*a.shape, a.pose(), *b.shape, b.pose(), input.farther[k]);
        }
    });
    const std::vector<float> motion = narrowMotion(input.bodies), vertices = narrow(table.vertices, 3), farther = narrow(input.farther, 1);
    DeviceArray<int> pairs(device, input.pairs.size()), shapeOf(device, table.shapeOf.size());
    DeviceArray<float> bodies(device, motion.size()), points(device, vertices.size()), limits(device, farther.size());
    DeviceArray<ShapeDataF> shapes(device, table.shapes.size());
    DeviceArray<ClosestPointsF> out(device, size_t(count));
    pairs.upload(input.pairs), shapeOf.upload(table.shapeOf), bodies.upload(motion), points.upload(vertices), limits.upload(farther);
    shapes.upload(narrowShapes(table.shapes));
    void* arguments[] = {pairs.argument(), &count, bodies.argument(), shapeOf.argument(), shapes.argument(), points.argument(), limits.argument(), out.argument()};
    const Function kernel = device.function("closestPairs");
    const double kernelMicro = fastest(3, [&] { device.launch(kernel, count, arguments), device.synchronize(); });
    std::vector<ClosestPointsF> gpu;
    out.download(gpu);
    report(title, count, hostMicro, kernelMicro, cpu, gpu);
}

} // namespace

int probeFloat() {
    const Device device(kKernelsFloatPtx);
    if (!sameLayout(device)) return std::puts("float: раскладка структур модуля KernelsFloat не та"), 1;
    probeFloat(device, sceneInput(), "сцены");
    for (int count : {1600, 20000, 100000}) probeFloat(device, randomInput(count), "случайные");
    return 0;
}

} // namespace kp::gpu
