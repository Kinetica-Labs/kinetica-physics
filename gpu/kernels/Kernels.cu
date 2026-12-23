// Ядра видеокарты. Собирается clang в PTX без CUDA SDK (gpu/CMakeLists.txt): формулы берутся из тех же
// заголовков, что у CPU, — #pragma делает их функциями и хоста, и карты. Слияния умножения со сложением
// нет (-ffp-contract=off, в PTX команды .rn, которые ptxas не сливает), деление и корень округляются
// правильно (div.rn.f64, sqrt.rn.f64), поэтому ответ ядра обязан совпасть с CPU бит в бит.

#ifdef KP_HOST_KERNELS
#include "../host/HostShim.h"
#else
#define __host__ __attribute__((host))
#define __device__ __attribute__((device))
#define __global__ __attribute__((global))
#endif

// Стандартная библиотека — до #pragma: внутри неё заголовки libc++ стали бы функциями карты и переопределили бы new.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <limits>

#ifndef KP_HOST_KERNELS
#include <__clang_cuda_builtin_vars.h>
#endif

#pragma clang force_cuda_host_device begin
#include <collision/broadphase/ReachBounds.h>
#include <collision/narrowphase/GjkCore.h>
#include <collision/narrowphase/HullClip.h>
#include <collision/shapes/Support.h>
#include <dynamics/time_stepping/StepKinematics.h>
#include "Cubes.h"
#include "Hulls.h"
#pragma clang force_cuda_host_device end

namespace {

__device__ int threadNumber() { return int(blockIdx.x * blockDim.x + threadIdx.x); }

// Многогранник формы shape из общих массивов.
__device__ kp::HullView hullOf(const kp::gpu::HullArrays& in, int shape) {
    const kp::ShapeData& s = in.shapes[shape];
    const kp::gpu::HullRecord& h = in.hulls[shape];
    return {in.vertices + s.firstVertex, s.vertexCount, in.faces + h.firstFace, h.faceCount, in.loops + h.firstLoop, in.edges + h.firstEdge, h.edgeCount,
            h.outerFace, s.boundingRadius};
}

// Ось пары прошлого кадра (Box3D b3SATCache): вид оси (SeparatingAxis::Kind; −1 — оси нет), грани или рёбра, зазор вдоль неё.
struct AxisCache {
    int kind = -1, featureA = 0, featureB = 0;
    kp::Real separation = 0;
};

// Ось кэша при нынешних позах — нормаль от A к B и зазор вдоль неё; false — оси нет (пустой кэш, параллельные рёбра).
// Формулы осей — как в HullCore.h: faceAxis, bestFaceInA, bestEdgePair. У пары рёбер зазор — тел целиком (опорные точки вдоль
// оси), а не двух рёбер: рёбра брусков, прошедших друг сквозь друга, «расходятся», и пара навсегда теряла контакт (H148).
__device__ bool cachedAxis(const kp::TransformedView& A, const kp::TransformedView& B, const AxisCache& cache, kp::SeparatingAxis& axis) {
    using Kind = kp::SeparatingAxis::Kind;
    if (cache.kind == int(Kind::FaceA)) {
        const kp::Vector3 n = A.normals[cache.featureA];
        return axis = {Kind::FaceA, n.dot(B.support(-1 * n) - A.pointOnFace(cache.featureA)), n, cache.featureA, 0}, true;
    }
    if (cache.kind == int(Kind::FaceB)) {
        const kp::Vector3 n = B.normals[cache.featureB];
        return axis = {Kind::FaceB, n.dot(A.support(-1 * n) - B.pointOnFace(cache.featureB)), -1 * n, 0, cache.featureB}, true;
    }
    if (cache.kind != int(Kind::EdgePair)) return false;
    const kp::HullEdge &ea = A.shape.edges[cache.featureA], &eb = B.shape.edges[cache.featureB];
    const kp::Vector3 tailA = A.vertices[ea.tail], tailB = B.vertices[eb.tail], d = (A.vertices[ea.head] - tailA).cross(B.vertices[eb.head] - tailB);
    const kp::Real length = d.length();
    if (!(length > 0)) return false;
    const kp::Vector3 n = (d.dot(tailA - A.centre) < 0 ? -1 / length : 1 / length) * d;
    return axis = {Kind::EdgePair, n.dot(B.support(-1 * n) - A.support(n)), n, cache.featureA, cache.featureB}, true;
}

// Ось контакта с кэшем: ось прошлого кадра ещё разделяет тела дальше запаса — пары нет; грань прошлого кадра, зазор вдоль
// которой сменился меньше tolerance, — ось контакта без полного поиска (Box3D b3CollideHulls). Иначе — полный поиск. false —
// тела дальше запаса. Пустой кэш (kind = −1) — путь CPU (HullVsHullAlgorithm::clipFaces) без отличий. Vertices, Faces — ёмкость
// таблиц процессора.
template <int Vertices, int Faces>
__device__ bool contactAxis(const kp::TransformedView& A, const kp::TransformedView& B, kp::Real margin, kp::Real boundary, kp::Real tolerance,
                            AxisCache& cache, kp::SeparatingAxis& axis) {
    const bool known = cachedAxis(A, B, cache, axis);
    if (known && axis.separation > margin) return false;
    const kp::Real change = axis.separation - cache.separation;
    if (known && axis.kind != kp::SeparatingAxis::Kind::EdgePair && change < tolerance && change > -tolerance) return true;
    kp::Real maximum;
#ifdef KP_HOST_KERNELS
    // У процессора смешанные произведения рёбер с гранями — таблицами, как у CPU (ArcSides::table): 2 · рёбра · грани вместо
    // четырёх на каждую пару рёбер; значения те же — ответ тот же. Карте таблица стоит памяти.
    constexpr int kEdges = Vertices + Faces - 2; // рёбер у выпуклого многогранника: V + F − 2
    kp::Real sidesA[kEdges * Faces], sidesB[kEdges * Faces];
    axis = kp::sat::scanAxes(A, B, boundary, maximum, {&A, &B, -1, sidesA}, {&B, &A, 1, sidesB}, margin); // дальше запаса — ответ «нет» сразу
#else
    axis = kp::sat::scanAxes(A, B, boundary, maximum, {&A, &B, -1, nullptr}, {&B, &A, 1, nullptr}, margin); // дальше запаса — ответ «нет» сразу
#endif
    // Тела разделены: показавшая это ось — в память пары, как у b3CollideHulls Box3D; следующий кадр проверит её одной опорной
    // точкой. Зазор памяти — бесконечность: ось годится доказать разделение, но осью контакта без полного поиска не станет.
    const bool separated = maximum > margin;
    cache = separated && axis.separation > margin ? AxisCache{int(axis.kind), axis.featureA, axis.featureB, std::numeric_limits<kp::Real>::infinity()} : AxisCache{};
    return !separated;
}

// Опорная вершина многогранника в его осях вдоль d — как TransformedView::support: первая с наибольшим v · d.
__device__ kp::Vector3 localSupport(const kp::HullView& hull, kp::Vector3 d) {
    int best = 0;
    kp::Real most = hull.vertices[0].dot(d);
    for (int i = 1; i < hull.vertexCount; ++i)
        if (const kp::Real along = hull.vertices[i].dot(d); along > most) most = along, best = i;
    return hull.vertices[best];
}

// Ось грани из кэша ещё разделяет тела дальше запаса — доказательство без перевода всего многогранника, как у Box3D
// (b3CollideHulls: одна опорная точка). Грань B: те же числа, что cachedAxis по полным видам, — ответ тот же. Грань A: опорная
// вершина B ищется в осях B, переводится одна; выбранная вершина может отличаться от полного перебора на округление, поэтому
// отказ — только с запасом slack, иначе решает полный путь (contactAxis). false — доказать не вышло.
__device__ bool cachedApart(const kp::HullView& a, const kp::HullView& b, const kp::Transform& pose, const AxisCache& cache, kp::Real margin) {
    using Kind = kp::SeparatingAxis::Kind;
    if (cache.kind == int(Kind::FaceB)) {
        const kp::Vector3 n = pose.direction(b.faces[cache.featureB].normal), onB = pose.point(b.vertices[b.loops[b.faces[cache.featureB].first]]);
        return n.dot(localSupport(a, -1 * n) - onB) > margin;
    }
    if (cache.kind != int(Kind::FaceA)) return false;
    const kp::Vector3 n = a.faces[cache.featureA].normal, onA = a.vertices[a.loops[a.faces[cache.featureA].first]];
    const kp::Real slack = 1024 * std::numeric_limits<kp::Real>::epsilon() * (a.boundingRadius + b.boundingRadius + pose.position.length());
    return n.dot(pose.point(localSupport(b, pose.localDirection(-1 * n))) - onA) > margin + slack;
}

// Точки контакта двух многогранников в contact — как HullVsHullAlgorithm::clipFaces на CPU: разделяющая ось (HullCore.h),
// её уточнение и отсечение граней (HullClip.h). Смешанные произведения рёбер с гранями считаются на месте, без таблиц.
// cache — ось пары прошлого кадра (contactAxis); на выходе — ось этого кадра, у тел дальше запаса — пусто. Рабочие массивы нити — на
// Vertices вершин и Faces граней; многогранник больше — count = −1.
template <int Vertices, int Faces>
__device__ void hullContactWithin(const kp::HullView& a, const kp::Transform& poseA, const kp::HullView& b, const kp::Transform& poseB, kp::Real margin,
                              kp::Real touching, kp::Real boundary, kp::Real tolerance, kp::gpu::HullContact& contact, AxisCache& cache) {
    using namespace kp;
    contact.count = 0;
    if (a.vertexCount > Vertices || b.vertexCount > Vertices || a.faceCount > Faces || b.faceCount > Faces) {
        contact.count = -1;
        return;
    }
    if (cachedApart(a, b, poseA.relative(poseB), cache, margin)) return;
    Vector3 vertices[Vertices], normals[2][Faces];
    const TransformedView A = localView(a, normals[0]), B = transformedView(b, poseA.relative(poseB), vertices, normals[1]);
    SeparatingAxis axis;
    if (!contactAxis<Vertices, Faces>(A, B, margin, boundary, tolerance, cache, axis)) return;
    ContactCandidate points[2][3 * Vertices];
    int vertexOf[2][3 * Vertices];
    const ClipScratch scratch{{points[0], points[1]}, {vertexOf[0], vertexOf[1]}, clipCapacity(a, b)};
    if (!clip::settleAxis(axis, A, B, margin, touching, boundary, scratch)) return;
    cache = {int(axis.kind), axis.featureA, axis.featureB, axis.separation};
    contact.normal = poseA.direction(axis.normal);
    contact.faceOnB = axis.kind == SeparatingAxis::Kind::FaceB;
    clip::contactPoints(A, B, axis, margin, touching, boundary, scratch, [&](Vector3 onA, Vector3 onB, Real separation, std::uint32_t id) {
        if (const int k = contact.count++; k < gpu::HullContact::kPoints)
            contact.onA[k] = poseA.point(onA), contact.onB[k] = poseA.point(onB), contact.separation[k] = separation, contact.id[k] = id;
    });
}

// Пара малых многогранников (кубы, клинья) — с массивами на kHullVertices и kHullFaces, иначе — на kLargeHullVertices и
// kLargeHullFaces: числа те же, у малых пар память нити меньше.
__device__ void hullContactOf(const kp::HullView& a, const kp::Transform& poseA, const kp::HullView& b, const kp::Transform& poseB, kp::Real margin,
                              kp::Real touching, kp::Real boundary, kp::Real tolerance, kp::gpu::HullContact& contact, AxisCache& cache) {
    using kp::gpu::kHullVertices, kp::gpu::kHullFaces;
    if (a.vertexCount <= kHullVertices && b.vertexCount <= kHullVertices && a.faceCount <= kHullFaces && b.faceCount <= kHullFaces)
        return hullContactWithin<kHullVertices, kHullFaces>(a, poseA, b, poseB, margin, touching, boundary, tolerance, contact, cache);
    hullContactWithin<kp::gpu::kLargeHullVertices, kp::gpu::kLargeHullFaces>(a, poseA, b, poseB, margin, touching, boundary, tolerance, contact, cache);
}

} // namespace

// Подшаг быстрого шага для всех тел: step_motion::advanceBody — та же функция, что у SoftStep.
extern "C" __global__ void advanceBodies(kp::MotionState* bodies, kp::SolverBody* states, const kp::step_motion::Pose* origin, int count, kp::Real h) {
    const int i = threadNumber();
    if (i < count) kp::step_motion::advanceBody(bodies[i], states[i], origin[i], h);
}

// Бруски досягаемости всех тел: reachBoundsOf и supportOf — те же функции, что у PairFinder и классов форм.
extern "C" __global__ void reachBounds(const kp::MotionState* bodies, const int* shapeOf, const kp::ShapeData* shapes, const kp::Vector3* vertices,
                                       const kp::Real* fastest, int count, kp::Vector3 gravity, kp::Real h, kp::Real contactDistance, kp::Real slack,
                                       kp::Bounds* out) {
    const int i = threadNumber();
    if (i >= count || shapeOf[i] < 0) return;
    const kp::ShapeData& shape = shapes[shapeOf[i]];
    const auto support = [&](kp::Vector3 d) { return kp::supportOf(shape, vertices, d); };
    out[i] = kp::reachBoundsOf(bodies[i].position, bodies[i].orientation, shape.radius, support, fastest[i], gravity, h, contactDistance, slack);
}

// Ближайшие точки пар тел (pairs — по два номера на пару): closestPointsOf — тот же GJK, что у closestPoints на CPU.
extern "C" __global__ void closestPairs(const int* pairs, int count, const kp::MotionState* bodies, const int* shapeOf, const kp::ShapeData* shapes,
                                        const kp::Vector3* vertices, const kp::Real* farther, kp::ClosestPoints* out) {
    const int k = threadNumber();
    if (k >= count) return;
    const int i = pairs[2 * k], j = pairs[2 * k + 1];
    const kp::Transform poseA{bodies[i].position, bodies[i].orientation}, poseB{bodies[j].position, bodies[j].orientation};
    out[k] = kp::closestPointsOf(shapes[shapeOf[i]], vertices, poseA, shapes[shapeOf[j]], vertices, poseB, farther[k]);
}

// Точки контакта пар многогранников (pairs — по два номера на пару): то же построение, что у HullVsHullAlgorithm::clipFaces на CPU.
extern "C" __global__ void hullContacts(const int* pairs, int count, const kp::MotionState* bodies, const int* shapeOf, kp::gpu::HullArrays hulls, kp::Real margin,
                                        kp::Real touching, kp::Real boundary, kp::gpu::HullContact* out) {
    const int k = threadNumber();
    if (k >= count) return;
    const int i = pairs[2 * k], j = pairs[2 * k + 1];
    const kp::Transform poseA{bodies[i].position, bodies[i].orientation}, poseB{bodies[j].position, bodies[j].orientation};
    AxisCache none; // без кэша — тот же путь, что HullVsHullAlgorithm::clipFaces: ответ бит в бит с CPU (G3)
    hullContactOf(hullOf(hulls, shapeOf[i]), poseA, hullOf(hulls, shapeOf[j]), poseB, margin, touching, boundary, 0, out[k], none);
}

// Раскладка структур на карте: размеры сверяются с CPU перед копированием байт в байт.
extern "C" __global__ void layout(int* sizes) {
    sizes[0] = int(sizeof(kp::MotionState)), sizes[1] = int(sizeof(kp::SolverBody)), sizes[2] = int(sizeof(kp::step_motion::Pose));
    sizes[3] = int(sizeof(kp::ShapeData)), sizes[4] = int(sizeof(kp::Bounds)), sizes[5] = int(sizeof(kp::ClosestPoints));
    sizes[6] = int(sizeof(kp::HullFace)), sizes[7] = int(sizeof(kp::gpu::HullContact));
}

// Пустое ядро: цена одного запуска.
extern "C" __global__ void empty() {}

// Пропускная способность арифметики: восемь независимых цепочек x ← x·a + b на нить, умножение и сложение —
// отдельные команды, как в движке. Операций на нить: rounds · 8 · 2.
template <class T> __device__ void multiplyAdd(T* out, int rounds, T a, T b) {
    T x[8];
    for (int k = 0; k < 8; ++k) x[k] = T(threadNumber() + k);
    for (int r = 0; r < rounds; ++r)
        for (int k = 0; k < 8; ++k) x[k] = x[k] * a + b;
    T sum = 0;
    for (int k = 0; k < 8; ++k) sum += x[k];
    out[threadNumber()] = sum;
}
extern "C" __global__ void multiplyAdd64(double* out, int rounds, double a, double b) { multiplyAdd(out, rounds, a, b); }
extern "C" __global__ void multiplyAdd32(float* out, int rounds, float a, float b) { multiplyAdd(out, rounds, a, b); }

// --- Массовый режим M1 (research/gpu.md): шары одного радиуса во float, данные живут на карте ---
// Сетка: ячейка — диаметр шара. Каждый подшаг шары переставляются в памяти по ячейкам (сортировка подсчётом: счёт,
// префиксная сумма, раздача мест, порядок внутри ячейки — по прежнему номеру), поэтому соседи из одной ячейки лежат подряд
// (Green, «Particle Simulation using CUDA», 2010). Решатель — позиционный, Гаусс — Зейдель по ячейкам 27 цветов: ячейки
// одного цвета отстоят на три и общих соседей не имеют, их шары считаются одновременно; внутри ячейки одна нить идёт
// по её шарам по порядку (как «dual grid» в Bullet 3, Coumans, GDC 2013, с. 44).

namespace {

struct GridCell {
    int x, y, z;
};

__device__ GridCell cellAt(kp::Vector3 p, kp::Vector3 lower, kp::Real cell, int nx, int ny, int nz) {
    const auto clampTo = [](int v, int n) { return v < 0 ? 0 : v >= n ? n - 1 : v; };
    return {clampTo(int((p.x - lower.x) / cell), nx), clampTo(int((p.y - lower.y) / cell), ny), clampTo(int((p.z - lower.z) / cell), nz)};
}

constexpr int kScanBlock = 1024;

} // namespace

extern "C" __global__ void spherePredict(kp::Vector3* x, kp::Vector3* previous, kp::Vector3* v, int n, kp::Vector3 gravity, kp::Real h) {
    const int i = threadNumber();
    if (i >= n) return;
    previous[i] = x[i], v[i] += h * gravity, x[i] += h * v[i];
}

extern "C" __global__ void gridClear(int* count, int* fill, int cells) {
    const int c = threadNumber();
    if (c < cells) count[c] = 0, fill[c] = 0;
}

extern "C" __global__ void gridCount(const kp::Vector3* x, int n, kp::Vector3 lower, kp::Real cell, int nx, int ny, int nz, int* count, int* cellOf) {
    const int i = threadNumber();
    if (i >= n) return;
    const GridCell g = cellAt(x[i], lower, cell, nx, ny, nz);
    cellOf[i] = (g.z * ny + g.y) * nx + g.x;
    __atomic_fetch_add(&count[cellOf[i]], 1, __ATOMIC_RELAXED);
}

// Префиксная сумма счёта ячеек: блок из kScanBlock нитей (Хиллис — Стил в общей памяти), затем суммы блоков одной нитью,
// затем прибавка суммы предыдущих блоков. Целые — ответ от порядка не зависит.
extern "C" __global__ void gridScanBlocks(const int* count, int* start, int* blockSums, int cells) {
#ifdef KP_HOST_KERNELS
    int sum = 0; // на процессоре блок считает одна нить — сумма по порядку
    for (int i = int(blockIdx.x) * kScanBlock; i < (int(blockIdx.x) + 1) * kScanBlock; ++i) {
        const int value = i < cells ? count[i] : 0;
        if (i < cells) start[i] = sum;
        sum += value;
    }
    blockSums[blockIdx.x] = sum;
    return;
#endif
    __attribute__((shared)) int buffer[kScanBlock];
    const int t = int(threadIdx.x), i = int(blockIdx.x) * kScanBlock + t;
    const int value = i < cells ? count[i] : 0;
    buffer[t] = value;
    __nvvm_bar_sync(0);
    for (int offset = 1; offset < kScanBlock; offset *= 2) {
        const int add = t >= offset ? buffer[t - offset] : 0;
        __nvvm_bar_sync(0);
        buffer[t] += add;
        __nvvm_bar_sync(0);
    }
    if (i < cells) start[i] = buffer[t] - value;
    if (t == kScanBlock - 1) blockSums[blockIdx.x] = buffer[t];
}

extern "C" __global__ void gridScanSums(int* blockSums, int blocks) {
    if (threadNumber() != 0) return;
    int sum = 0;
    for (int b = 0; b < blocks; ++b) {
        const int value = blockSums[b];
        blockSums[b] = sum, sum += value;
    }
}

extern "C" __global__ void gridAddOffsets(int* start, const int* blockSums, int cells) {
    const int c = threadNumber();
    if (c < cells) start[c] += blockSums[c / kScanBlock];
}

extern "C" __global__ void gridScatter(const int* cellOf, const int* start, int* fill, int* order, int n) {
    const int i = threadNumber();
    if (i < n) order[start[cellOf[i]] + __atomic_fetch_add(&fill[cellOf[i]], 1, __ATOMIC_RELAXED)] = i;
}

// Порядок в ячейке — по прежнему номеру: атомарная раздача мест его не задаёт.
extern "C" __global__ void gridSortRanges(const int* start, const int* count, int* order, int cells) {
    const int c = threadNumber();
    if (c >= cells) return;
    int* s = order + start[c];
    for (int a = 1; a < count[c]; ++a)
        for (int b = a; b > 0 && s[b - 1] > s[b]; --b) {
            const int value = s[b];
            s[b] = s[b - 1], s[b - 1] = value;
        }
}

extern "C" __global__ void sphereGather(const int* order, const kp::Vector3* x, const kp::Vector3* previous, const kp::Vector3* v, kp::Vector3* x2,
                                        kp::Vector3* previous2, kp::Vector3* v2, int n) {
    const int k = threadNumber();
    if (k < n) x2[k] = x[order[k]], previous2[k] = previous[order[k]], v2[k] = v[order[k]];
}

// Ячейки цвета color (0…26): по одной нити на ячейку. Шар берёт на себя долю перекрытия с каждым соседом (их позиции —
// уже обновлённые ячейками прежних цветов): у верхнего шара пары доля больше — масштаб масс по высоте (Macklin и др.,
// 2014): опора проходит по куче снизу вверх за один проход. Доля 0,5 + 0,5 s / (1 + |s|), s = stacking · Δy / диаметр.
// average = 1 — поправки усредняются по контактам, 0 — складываются; ω — множитель. Шар выталкивается из стенок ящика.
extern "C" __global__ void sphereSolveCells(kp::Vector3* x, kp::Vector3 lower, kp::Real cell, int nx, int ny, int nz, const int* start, const int* count,
                                            int color, kp::Real radius, kp::Vector3 boxLow, kp::Vector3 boxHigh, kp::Real omega, kp::Real stacking, int average) {
    const int t = threadNumber(), sx = (nx + 2) / 3, sy = (ny + 2) / 3, sz = (nz + 2) / 3;
    if (t >= sx * sy * sz) return;
    const int cx = 3 * (t % sx) + color % 3, cy = 3 * (t / sx % sy) + color / 3 % 3, cz = 3 * (t / (sx * sy)) + color / 9;
    if (cx >= nx || cy >= ny || cz >= nz) return;
    const int own = (cz * ny + cy) * nx + cx;
    const kp::Real reach = 2 * radius;
    for (int i = start[own]; i < start[own] + count[own]; ++i) {
        const kp::Vector3 p = x[i];
        kp::Vector3 correction;
        int contacts = 0;
        for (int z = cz - 1; z <= cz + 1; ++z)
            for (int y = cy - 1; y <= cy + 1; ++y)
                for (int xx = cx - 1; xx <= cx + 1; ++xx) {
                    if (xx < 0 || y < 0 || z < 0 || xx >= nx || y >= ny || z >= nz) continue;
                    const int c = (z * ny + y) * nx + xx;
                    for (int j = start[c]; j < start[c] + count[c]; ++j) {
                        const kp::Vector3 d = p - x[j];
                        const kp::Real squared = d.dot(d);
                        if (j == i || squared >= reach * reach) continue;
                        if (squared <= 0) {
                            correction.x += (i < j ? kp::Real(-0.5) : kp::Real(0.5)) * reach, ++contacts;
                            continue;
                        }
                        const kp::Real distance = kp::sqrt(squared), s = stacking * d.y / reach;
                        const kp::Real share = kp::Real(0.5) + kp::Real(0.5) * s / (1 + (s < 0 ? -s : s));
                        correction += (share * (reach - distance) / distance) * d, ++contacts;
                    }
                }
        kp::Vector3 q = contacts ? p + (omega / kp::Real(average ? contacts : 1)) * correction : p;
        q.x = q.x < boxLow.x + radius ? boxLow.x + radius : q.x > boxHigh.x - radius ? boxHigh.x - radius : q.x;
        q.y = q.y < boxLow.y + radius ? boxLow.y + radius : q.y > boxHigh.y - radius ? boxHigh.y - radius : q.y;
        q.z = q.z < boxLow.z + radius ? boxLow.z + radius : q.z > boxHigh.z - radius ? boxHigh.z - radius : q.z;
        x[i] = q;
    }
}

extern "C" __global__ void sphereUpdate(const kp::Vector3* x, const kp::Vector3* previous, kp::Vector3* v, int n, kp::Real h, kp::Real damping) {
    const int i = threadNumber();
    if (i < n) v[i] = (1 / (h * (1 + h * damping))) * (x[i] - previous[i]);
}

// Наибольшее перекрытие двух шаров (м) и число шаров с перекрытием больше tolerance; нечисла в позициях.
extern "C" __global__ void sphereDeepest(const kp::Vector3* x, int n, kp::Vector3 lower, kp::Real cell, int nx, int ny, int nz, const int* start,
                                         const int* count, kp::Real radius, kp::Real tolerance, unsigned* deepest, int* deep, int* broken) {
    const int i = threadNumber();
    if (i >= n) return;
    const kp::Vector3 p = x[i];
    if (!kp::isFinite(p.x) || !kp::isFinite(p.y) || !kp::isFinite(p.z)) return void(__atomic_fetch_add(broken, 1, __ATOMIC_RELAXED));
    const GridCell g = cellAt(p, lower, cell, nx, ny, nz);
    kp::Real most = 0;
    for (int z = g.z - 1; z <= g.z + 1; ++z)
        for (int y = g.y - 1; y <= g.y + 1; ++y)
            for (int xx = g.x - 1; xx <= g.x + 1; ++xx) {
                if (xx < 0 || y < 0 || z < 0 || xx >= nx || y >= ny || z >= nz) continue;
                const int c = (z * ny + y) * nx + xx;
                for (int j = start[c]; j < start[c] + count[c]; ++j)
                    if (j != i) {
                        const kp::Real depth = 2 * radius - (p - x[j]).length();
                        most = depth > most ? depth : most;
                    }
            }
    if (most > tolerance) __atomic_fetch_add(deep, 1, __ATOMIC_RELAXED);
    unsigned bits;
    __builtin_memcpy(&bits, &most, sizeof(bits));
    __atomic_fetch_max(deepest, bits, __ATOMIC_RELAXED);
}

#include "BodyKernels.cu" // раньше кубов: силу извне прикладывает и ядро острова
#include "CubeKernels.cu"
#include "JointKernels.cu"
#include "SleepKernels.cu"
