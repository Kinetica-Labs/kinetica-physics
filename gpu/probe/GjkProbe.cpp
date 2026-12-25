// G2 плана research/gpu.md: ближайшие точки пар тел на карте (ядро closestPairs) против closestPoints на CPU — каждое
// поле ответа побайтно; пары близких тел стандартных сцен после 30 кадров и случайные пары всех 16 сочетаний форм, в
// том числе глубоко перекрытые цилиндры (ужатие ядра); половина пар с пределом 2 см, половина без предела.

#include "Device.h"
#include "ShapeTable.h"
#include "PairInputs.h"
#include "Timing.h"

#include <collision/narrowphase/ClosestPoints.h>

#include <cstdio>
#include <cstring>
#include <limits>

namespace kp::gpu {
namespace {

bool same(const void* a, const void* b, size_t bytes) { return std::memcmp(a, b, bytes) == 0; }

// Поля по одному: в промежутках между полями структуры байты не определены.
bool sameAnswer(const ClosestPoints& a, const ClosestPoints& b) {
    return same(&a.distance, &b.distance, sizeof(Real)) && same(&a.onA, &b.onA, sizeof(Vector3)) && same(&a.onB, &b.onB, sizeof(Vector3)) &&
           same(&a.normal, &b.normal, sizeof(Vector3)) && a.coresOverlap == b.coresOverlap && a.iterations == b.iterations && a.beyond == b.beyond;
}

int probeGjk(const Device& device, const PairInput& input, const char* title) {
    const ShapeTable table = ShapeTable::of(input.bodies);
    const std::vector<MotionState> motion(input.bodies.begin(), input.bodies.end());
    int count = int(input.farther.size());
    const size_t answers = size_t(count);
    std::vector<ClosestPoints> cpu(answers), gpu(answers);
    const double hostMicro = fastest(3, [&] {
        for (int k = 0; k < count; ++k) {
            const Body &a = input.bodies[size_t(input.pairs[size_t(2 * k)])], &b = input.bodies[size_t(input.pairs[size_t(2 * k + 1)])];
            cpu[size_t(k)] = closestPoints(*a.shape, a.pose(), *b.shape, b.pose(), input.farther[size_t(k)]);
        }
    });
    DeviceArray<int> pairs(device, input.pairs.size()), shapeOf(device, table.shapeOf.size());
    DeviceArray<MotionState> bodies(device, motion.size());
    DeviceArray<ShapeData> shapes(device, table.shapes.size());
    DeviceArray<Vector3> vertices(device, table.vertices.size());
    DeviceArray<Real> farther(device, input.farther.size());
    DeviceArray<ClosestPoints> out(device, size_t(count));
    pairs.upload(input.pairs), shapeOf.upload(table.shapeOf), bodies.upload(motion), shapes.upload(table.shapes), vertices.upload(table.vertices);
    farther.upload(input.farther);
    void* arguments[] = {pairs.argument(), &count, bodies.argument(), shapeOf.argument(), shapes.argument(), vertices.argument(), farther.argument(), out.argument()};
    const Function kernel = device.function("closestPairs");
    const double kernelMicro = fastest(3, [&] { device.launch(kernel, count, arguments), device.synchronize(); });
    out.download(gpu);
    int differing = 0, overlapping = 0;
    for (int k = 0; k < count; ++k) differing += !sameAnswer(cpu[size_t(k)], gpu[size_t(k)]), overlapping += cpu[size_t(k)].coresOverlap;
    std::printf("G2 %-9s пар %6d (ядра перекрыты %d): CPU %9.1f мкс, ядро %8.1f мкс, ответов различается %d\n", title, count, overlapping, hostMicro,
                kernelMicro, differing);
    return differing;
}

} // namespace

int probeGjk(const Device& device) {
    int differing = probeGjk(device, sceneInput(), "сцены");
    for (int count : {1600, 20000, 100000}) differing += probeGjk(device, randomInput(count), "случайные");
    std::printf("G2: %s\n", differing == 0 ? "да — GJK на карте бит в бит как на CPU" : "нет — ответы различаются");
    return differing;
}

} // namespace kp::gpu
