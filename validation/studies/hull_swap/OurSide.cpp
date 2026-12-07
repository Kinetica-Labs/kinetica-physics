// Наша сторона подмены (ядра с внешними именами — те же, что в kinetica-kernels-host: прибор собирается с
// --allow-multiple-definition): поиск площадки массового режима (hullContactOf с осью прошлого кадра) и отбор четырёх точек (patchOf) —
// тот же код ядер процессора, собранный, как gpu/host/HostKernels.cpp, во float с пространством имён kp_float.

#include "Swap.h"

#include <chrono>
#include <cstddef>
#include <tuple>
#include <type_traits>
#include <utility>
#if defined(__SSE__)
#include <immintrin.h>
#endif

#define kp kp_float
#define KP_REAL float
#define KP_HOST_KERNELS
#include "../../../gpu/kernels/Kernels.cu"

// kContactDistance (collision/ContactPair.h) и kOnBoundary (collision/shapes/Flat.h) — как у CubeSystem: 1e-4 м и 1e-9 м.

namespace {
struct OurHull {
    std::vector<kp::Vector3> vertices;
    std::vector<kp::HullFace> faces;
    std::vector<kp::HullEdge> edges;
    kp::HullView view;
};

void build(const SwapHull& h, OurHull& o) {
    for (size_t i = 0; i < h.vertices.size(); i += 3) o.vertices.push_back({h.vertices[i], h.vertices[i + 1], h.vertices[i + 2]});
    for (size_t f = 0; f < h.offsets.size(); ++f)
        o.faces.push_back({{h.normals[3 * f], h.normals[3 * f + 1], h.normals[3 * f + 2]}, h.offsets[f], h.faceFirst[f], h.faceCount[f], false});
    for (size_t e = 0; e < h.edges.size(); e += 4) o.edges.push_back({h.edges[e], h.edges[e + 1], h.edges[e + 2], h.edges[e + 3]});
    o.view = {o.vertices.data(), int(o.vertices.size()), o.faces.data(), int(o.faces.size()), h.loops.data(), o.edges.data(), int(o.edges.size()), h.outerFace, h.radius};
}

kp::Transform poseOf(const SwapPose& s) {
    return {kp::Vector3{s.p[0], s.p[1], s.p[2]}, kp::Quaternion{s.q[0], s.q[1], s.q[2], s.q[3]}};
}
// Ступени hullContactOf (Kernels.cu) с пустым кэшем; ответ — число из последней ступени, чтобы её не выбросил компилятор.
float staged(const kp::HullView& a, const kp::Transform& poseA, const kp::HullView& b, const kp::Transform& poseB, float margin, int stage) {
    using namespace kp;
    Vector3 vertices[2][gpu::kHullVertices], normals[2][gpu::kHullFaces];
    const TransformedView A = transformedView(a, Transform{}, vertices[0], normals[0]), B = transformedView(b, poseA.relative(poseB), vertices[1], normals[1]);
    if (stage == 1) return vertices[1][3].x + normals[1][2].y;
    constexpr int kEdges = gpu::kHullVertices + gpu::kHullFaces - 2;
    Real sidesA[kEdges * gpu::kHullFaces], sidesB[kEdges * gpu::kHullFaces], maximum;
    SeparatingAxis axis;
    if (stage == 7) {
        const Real tie = sat::axisRoundoff(A, B);
        axis = sat::bestFaceInA(A, B, 1e-9f, tie, maximum);
        if (maximum > margin) return axis.separation;
        return sat::bestEdgePair(A, B, axis, 1e-9f, tie, maximum, {&A, &B, -1, sidesA}, {&B, &A, 1, sidesB}, margin).separation;
    }
    if (stage == 2) return 0; // таблицы дуг теперь заполняет поиск оси — строки рёбер после отсева
    axis = sat::scanAxes(A, B, 1e-9f, maximum, {&A, &B, -1, sidesA}, {&B, &A, 1, sidesB}, margin);
    if (stage == 3 || maximum > margin) return axis.separation;
    ContactCandidate points[2][3 * gpu::kHullVertices];
    int vertexOf[2][3 * gpu::kHullVertices];
    const ClipScratch scratch{{points[0], points[1]}, {vertexOf[0], vertexOf[1]}, clipCapacity(a, b)};
    if (!clip::settleAxis(axis, A, B, margin, 1e-4f, 1e-9f, scratch)) return 0;
    if (stage == 4) return axis.separation;
    gpu::HullContact contact;
    contact.count = 0, contact.normal = poseA.direction(axis.normal);
    clip::contactPoints(A, B, axis, margin, 1e-4f, 1e-9f, scratch, [&](Vector3 onA, Vector3 onB, Real separation, std::uint32_t id) {
        if (const int k = contact.count++; k < gpu::HullContact::kPoints)
            contact.onA[k] = poseA.point(onA), contact.onB[k] = poseA.point(onB), contact.separation[k] = separation, contact.id[k] = id;
    });
    return stage == 5 ? float(contact.count) : float(patchOf(contact).count);
}
} // namespace

double oursStageCost(const SwapHull& hull, const std::vector<SwapPose>& now, const SwapPairs& pairs, float margin, int stage, int repeats) {
    OurHull h;
    build(hull, h);
    double best = 1e300;
    volatile float sink = 0;
    for (int r = 0; r < repeats; ++r) {
        float sum = 0;
        const auto start = std::chrono::steady_clock::now();
        for (const auto& [i, j] : pairs) sum += staged(h.view, poseOf(now[size_t(i)]), h.view, poseOf(now[size_t(j)]), margin, stage);
        best = std::min(best, std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - start).count());
        sink = sink + sum;
    }
    return best / double(pairs.size());
}

SwapCost oursCost(const SwapHull& hull, const std::vector<SwapPose>& before, const std::vector<SwapPose>& now, const SwapPairs& pairs, float margin,
                  float tolerance, bool warm, int repeats) {
    OurHull h;
    build(hull, h);
    std::vector<AxisCache> caches(pairs.size());
    const auto collide = [&](const std::vector<SwapPose>& poses, size_t k, AxisCache& cache) {
        kp::gpu::HullContact contact;
        hullContactOf(h.view, poseOf(poses[size_t(pairs[k].first)]), h.view, poseOf(poses[size_t(pairs[k].second)]), margin, 1e-4f,
                      1e-9f, tolerance, contact, cache);
        return patchOf(contact).count;
    };
    if (warm)
        for (size_t k = 0; k < pairs.size(); ++k) collide(before, k, caches[k]);
    SwapCost cost;
    double best = 1e300;
    for (int r = 0; r < repeats; ++r) {
        std::vector<AxisCache> work = caches;
        long touching = 0, count = 0, hits = 0;
        const auto start = std::chrono::steady_clock::now();
        for (size_t k = 0; k < pairs.size(); ++k) {
            const AxisCache old = work[k];
            const int n = collide(now, k, work[k]);
            touching += n > 0, count += n;
            hits += old.kind >= 0 && old.kind != int(kp::SeparatingAxis::Kind::EdgePair) && work[k].kind == old.kind && work[k].featureA == old.featureA &&
                    work[k].featureB == old.featureB;
        }
        const double ns = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - start).count();
        if (ns < best) best = ns, cost = {ns / double(pairs.size()), touching, count, hits};
    }
    return cost;
}
