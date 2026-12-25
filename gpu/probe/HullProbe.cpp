// G3 плана research/gpu.md: точки контакта пар многогранников на карте (ядро hullContacts) против
// HullVsHullAlgorithm::clipFaces на CPU — в double побайтно, во float (модуль KernelsFloat) — по ошибке точек. Пары:
// многогранники стандартных сцен после 30 кадров и случайные пары брусков — от глубокого перекрытия до зазора.

#include "Device.h"
#include "FloatData.h"
#include "PairInputs.h"
#include "ShapeTable.h"
#include "Timing.h"

#include <collision/ContactPair.h>
#include <collision/narrowphase/HullVsHullAlgorithm.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <type_traits>

extern const char kKernelsFloatPtx[];

namespace kp::gpu {
namespace {

constexpr Real kMargin = Real(0.02); // м: запас поиска точек, как у пар на подходе

// Только пары простых тел-многогранников (без частей и сдвига формы): у них поза тела — поза многогранника.
PairInput hullPairs(const PairInput& from) {
    PairInput out;
    out.bodies = from.bodies;
    const auto plain = [&](int i) { const Body& b = from.bodies[size_t(i)]; return b.shape && b.shape->hull() && !b.parts && !b.placed; };
    for (size_t k = 0; k < from.farther.size(); ++k)
        if (plain(from.pairs[2 * k]) && plain(from.pairs[2 * k + 1])) out.add(from.pairs[2 * k], from.pairs[2 * k + 1]);
    return out;
}

// Ответ CPU и его время, мкс.
std::vector<ContactManifold> cpuContacts(const PairInput& input, double& micro) {
    std::vector<ContactManifold> cpu(input.farther.size());
    micro = fastest(3, [&] {
        for (size_t k = 0; k < cpu.size(); ++k) {
            const Body &a = input.bodies[size_t(input.pairs[2 * k])], &b = input.bodies[size_t(input.pairs[2 * k + 1])];
            cpu[k] = HullVsHullAlgorithm::clipFaces(*a.shape->hull(), a.pose(), *b.shape->hull(), b.pose(), kMargin, kContactDistance);
        }
    });
    return cpu;
}

bool same(const void* a, const void* b, size_t bytes) { return std::memcmp(a, b, bytes) == 0; }

bool sameAnswer(const ContactManifold& cpu, const HullContact& gpu) {
    if (cpu.count != gpu.count) return false;
    if (cpu.count == 0) return true;
    bool equal = same(&cpu.normal, &gpu.normal, sizeof(Vector3)) && cpu.faceOnB == gpu.faceOnB;
    for (int k = 0; k < std::min(cpu.count, HullContact::kPoints); ++k) {
        const ContactPoint& p = cpu.points[size_t(k)];
        equal = equal && same(&p.onA, &gpu.onA[k], sizeof(Vector3)) && same(&p.onB, &gpu.onB[k], sizeof(Vector3)) &&
                same(&p.separation, &gpu.separation[k], sizeof(Real)) && p.id == gpu.id[k];
    }
    return equal;
}

// Ядро на парах input; arrays — адреса таблицы форм на карте, bodies — тела в раскладке модуля.
template <class Answer>
double runKernel(const Device& device, const PairInput& input, const void* bodies, const HullArrays& arrays, const ShapeTable& table, std::vector<Answer>& out) {
    int count = int(input.farther.size());
    DeviceArray<int> pairs(device, input.pairs.size()), shapeOf(device, table.shapeOf.size());
    DeviceArray<Answer> answers(device, size_t(count));
    pairs.upload(input.pairs), shapeOf.upload(table.shapeOf);
    Real margin = kMargin, touching = kContactDistance, boundary = kOnBoundary;
    float marginF = float(margin), touchingF = float(touching), boundaryF = float(boundary);
    const bool narrow = std::is_same_v<Answer, HullContactF>;
    HullArrays hulls = arrays;
    void* arguments[] = {pairs.argument(), &count, &bodies, shapeOf.argument(), &hulls, narrow ? static_cast<void*>(&marginF) : &margin,
                         narrow ? static_cast<void*>(&touchingF) : &touching, narrow ? static_cast<void*>(&boundaryF) : &boundary, answers.argument()};
    const Function kernel = device.function("hullContacts");
    const double micro = fastest(3, [&] { device.launch(kernel, count, arguments), device.synchronize(); });
    answers.download(out);
    return micro;
}

int probeDouble(const Device& device, const PairInput& input, const char* title) {
    const ShapeTable table = ShapeTable::of(input.bodies);
    double hostMicro;
    const std::vector<ContactManifold> cpu = cpuContacts(input, hostMicro);
    const std::vector<MotionState> motion(input.bodies.begin(), input.bodies.end());
    DeviceArray<MotionState> bodies(device, motion.size());
    DeviceArray<ShapeData> shapes(device, table.shapes.size());
    DeviceArray<HullRecord> hulls(device, table.hulls.size());
    DeviceArray<Vector3> vertices(device, table.vertices.size());
    DeviceArray<HullFace> faces(device, table.faces.size());
    DeviceArray<int> loops(device, table.loops.size());
    DeviceArray<HullEdge> edges(device, table.edges.size());
    bodies.upload(motion), shapes.upload(table.shapes), hulls.upload(table.hulls), vertices.upload(table.vertices), faces.upload(table.faces);
    loops.upload(table.loops), edges.upload(table.edges);
    std::vector<HullContact> gpu;
    const double kernelMicro = runKernel(device, input, bodies.pointer(),
                                         {shapes.pointer(), hulls.pointer(), vertices.pointer(), faces.pointer(), loops.pointer(), edges.pointer()}, table, gpu);
    int differing = 0, touching = 0, skipped = 0;
    for (size_t k = 0; k < cpu.size(); ++k) skipped += gpu[k].count < 0, differing += gpu[k].count >= 0 && !sameAnswer(cpu[k], gpu[k]), touching += cpu[k].count > 0;
    std::printf("G3 %-9s пар %6zu (с точками %d, крупнее ядра %d): CPU %9.1f мкс, ядро %8.1f мкс, ответов различается %d\n", title, cpu.size(), touching, skipped,
                hostMicro, kernelMicro, differing);
    return differing;
}

double distance(const float (&f)[3], Vector3 d) {
    const double x = f[0] - d.x, y = f[1] - d.y, z = f[2] - d.z;
    return std::sqrt(x * x + y * y + z * z);
}

// Ошибка пары во float: наибольшее по точкам карты расстояние до ближайшей точки CPU — порядок точек может разойтись,
// если округление выбрало опорной другую из почти параллельных граней.
double pairError(const ContactManifold& cpu, const HullContactF& gpu) {
    double worst = 0;
    for (int p = 0; p < std::min(gpu.count, HullContact::kPoints); ++p) {
        double nearest = 1e300;
        for (const ContactPoint& q : cpu.points) nearest = std::min(nearest, std::max(distance(gpu.onA[p], q.onA), distance(gpu.onB[p], q.onB)));
        worst = std::max(worst, nearest);
    }
    return worst;
}

void reportFloat(const char* title, double hostMicro, double kernelMicro, const std::vector<ContactManifold>& cpu, const std::vector<HullContactF>& gpu) {
    std::vector<double> errors;
    int counts = 0, ids = 0;
    for (size_t k = 0; k < cpu.size(); ++k) {
        if (gpu[k].count < 0) continue;
        if (cpu[k].count != gpu[k].count) { ++counts; continue; }
        for (int p = 0; p < std::min(cpu[k].count, HullContact::kPoints); ++p) ids += gpu[k].id[p] != cpu[k].points[size_t(p)].id;
        if (cpu[k].count > 0) errors.push_back(pairError(cpu[k], gpu[k]));
    }
    std::sort(errors.begin(), errors.end());
    const auto at = [&](double q) { return errors.empty() ? 0.0 : errors[size_t(q * double(errors.size() - 1))] * 1e6; };
    std::printf("G3f %-8s пар %6zu: CPU double %9.1f мкс, ядро float %8.1f мкс (×%.1f); ошибка точек, мкм: медиана %.2f, 99 %% %.2f, наибольшая %.2f; "
                "число точек разошлось у %d пар, номер или порядок — у %d точек\n", title, cpu.size(), hostMicro, kernelMicro, hostMicro / kernelMicro, at(0.5), at(0.99),
                at(1), counts, ids);
}

void probeFloat(const Device& device, const PairInput& input, const char* title) {
    const ShapeTable table = ShapeTable::of(input.bodies);
    double hostMicro;
    const std::vector<ContactManifold> cpu = cpuContacts(input, hostMicro);
    const std::vector<float> motion = narrowMotion(input.bodies), points = narrow(table.vertices, 3);
    const std::vector<ShapeDataF> shapeData = narrowShapes(table.shapes);
    const std::vector<HullFaceF> faceData = narrowFaces(table.faces);
    DeviceArray<float> bodies(device, motion.size()), vertices(device, points.size());
    DeviceArray<ShapeDataF> shapes(device, shapeData.size());
    DeviceArray<HullRecord> hulls(device, table.hulls.size());
    DeviceArray<HullFaceF> faces(device, faceData.size());
    DeviceArray<int> loops(device, table.loops.size());
    DeviceArray<HullEdge> edges(device, table.edges.size());
    bodies.upload(motion), vertices.upload(points), shapes.upload(shapeData), hulls.upload(table.hulls), faces.upload(faceData);
    loops.upload(table.loops), edges.upload(table.edges);
    // Поля HullArrays — адреса на карте; типы их полей у модуля float другие, раскладка — та же (шесть указателей).
    const HullArrays arrays{shapes.pointer<ShapeData>(), hulls.pointer(), vertices.pointer<Vector3>(), faces.pointer<HullFace>(), loops.pointer(), edges.pointer()};
    std::vector<HullContactF> gpu;
    const double kernelMicro = runKernel(device, input, bodies.pointer(), arrays, table, gpu);
    reportFloat(title, hostMicro, kernelMicro, cpu, gpu);
}

} // namespace

int probeHulls(const Device& device) {
    const PairInput scenes = hullPairs(sceneInput());
    int differing = probeDouble(device, scenes, "сцены");
    for (int count : {1600, 20000, 100000}) differing += probeDouble(device, randomInput(count, 3), "бруски");
    std::printf("G3: %s\n", differing == 0 ? "да — точки контакта многогранников на карте бит в бит как на CPU" : "нет — ответы различаются");
    const Device floatDevice(kKernelsFloatPtx);
    probeFloat(floatDevice, scenes, "сцены");
    for (int count : {1600, 20000, 100000}) probeFloat(floatDevice, randomInput(count, 3), "бруски");
    return differing;
}

} // namespace kp::gpu
