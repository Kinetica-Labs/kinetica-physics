// Сторона Box3D подмены: b3CollideHulls на кубах (b3MakeCubeHull), кэш оси — b3SATCache пары, как у контакта Box3D.

#include "Swap.h"

#include <box3d/collision.h>
#include <box3d/math_functions.h>

#include <chrono>

namespace {
b3Transform transformOf(const SwapPose& s) {
    return {{s.p[0], s.p[1], s.p[2]}, {{s.q[1], s.q[2], s.q[3]}, s.q[0]}};
}
} // namespace

SwapCost box3dCost(float half, const std::vector<SwapPose>& before, const std::vector<SwapPose>& now, const SwapPairs& pairs, bool warm, int repeats) {
    const b3BoxHull box = b3MakeCubeHull(half);
    std::vector<b3SATCache> caches(pairs.size(), b3SATCache{});
    b3LocalManifoldPoint points[B3_MAX_MANIFOLD_POINTS];
    const auto collide = [&](const std::vector<SwapPose>& poses, size_t k, b3SATCache& cache) {
        b3LocalManifold m = {};
        m.points = points;
        b3CollideHulls(&m, B3_MAX_MANIFOLD_POINTS, &box.base, &box.base, b3InvMulTransforms(transformOf(poses[size_t(pairs[k].first)]), transformOf(poses[size_t(pairs[k].second)])), &cache);
        return m.pointCount;
    };
    if (warm)
        for (size_t k = 0; k < pairs.size(); ++k) collide(before, k, caches[k]);
    SwapCost cost;
    double best = 1e300;
    for (int r = 0; r < repeats; ++r) {
        std::vector<b3SATCache> work = caches;
        long touching = 0, count = 0, hits = 0;
        const auto start = std::chrono::steady_clock::now();
        for (size_t k = 0; k < pairs.size(); ++k) {
            const int n = collide(now, k, work[k]);
            touching += n > 0, count += n, hits += work[k].hit;
        }
        const double ns = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - start).count();
        if (ns < best) best = ns, cost = {ns / double(pairs.size()), touching, count, hits};
    }
    return cost;
}
