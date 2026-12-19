// Проход по опорам в скоростях (Guendelman, Bridson, Fedkiw 2003, shock propagation) — только там, где мягкие проходы вес не
// доносят: тяжёлое на лёгком. Опора касания — тело, толкающее другое вверх (нормаль ближе 45° к вертикали). Нагрузка тела —
// его масса и доли нагрузок тех, кто на нём стоит. Касание идёт в проход, если нагрузка верхнего тела больше ratio лёгкой массы
// пары: тонна на кубах по килограмму — да, столбик из 20 одинаковых кубов (нагрузка 19 масс) и висящая цепь — нет. Граф строится,
// только если в кадре касаются подвижные тела с отношением масс не меньше ratio.

#include "ContactConstraint.h"

#include <algorithm>

namespace kp::boxstep {
namespace {

constexpr float kSupportSlope = 0.70710678f; // cos 45°

// Граф опор: по касанию — опора и верхнее тело (−1 — касание не опорное); по телу — касания, где оно опора (подряд с first).
struct SupportGraph {
    StepArray<int> support, upper, first, carried, supportsOf;
};

SupportGraph buildGraph(const PairList& list, const StepArray<BodySolverData>& data, F3 up)
{
    const size_t n = data.size(), m = list.contacts.size();
    SupportGraph g{StepArray<int>(m, -1), StepArray<int>(m, -1), StepArray<int>(n + 1, 0), {}, StepArray<int>(n, 0)};
    for (size_t i = 0; i < m; ++i) {
        const ContactConstraint& c = list.contacts[i];
        const float rise = c.patch.normal.dot(up);
        const int lower = rise > kSupportSlope ? c.a : rise < -kSupportSlope ? c.b : -1;
        const int upper = lower == c.a ? c.b : c.a;
        if (lower < 0 || !(data[size_t(upper)].invMass > 0)) continue;
        g.support[i] = lower, g.upper[i] = upper;
        ++g.first[size_t(lower) + 1], ++g.supportsOf[size_t(upper)];
    }
    for (size_t b = 0; b < n; ++b) g.first[b + 1] += g.first[b];
    g.carried.resize(size_t(g.first[n]));
    StepArray<int> next(g.first.begin(), g.first.end() - 1);
    for (size_t i = 0; i < m; ++i)
        if (g.support[i] >= 0) g.carried[size_t(next[size_t(g.support[i])]++)] = int(i);
    return g;
}

// Тела от неподвижных опор вверх по графу (поиск в ширину); depth — число опор до неподвижного тела.
StepArray<int> fromGround(const SupportGraph& g, const StepArray<BodySolverData>& data, StepArray<int>& depth)
{
    StepArray<int> queue;
    for (size_t b = 0; b < data.size(); ++b)
        if (!(data[b].invMass > 0) && g.first[b + 1] > g.first[b]) depth[b] = 0, queue.push_back(int(b));
    for (size_t q = 0; q < queue.size(); ++q) {
        const size_t s = size_t(queue[q]);
        for (int k = g.first[s]; k < g.first[s + 1]; ++k) {
            const size_t u = size_t(g.upper[size_t(g.carried[size_t(k)])]);
            if (depth[u] < 0) depth[u] = depth[s] + 1, queue.push_back(int(u));
        }
    }
    return queue;
}

// Нагрузка тела, кг: масса плюс доля нагрузки каждого стоящего на нём (поровну между опорами этого тела).
StepArray<float> loads(const SupportGraph& g, const StepArray<BodySolverData>& data, const StepArray<int>& queue,
                       const StepArray<int>& depth)
{
    StepArray<float> load(data.size(), 0.0f);
    for (size_t q = queue.size(); q-- > 0;) {
        const size_t b = size_t(queue[q]);
        if (!(data[b].invMass > 0)) continue;
        load[b] = 1 / data[b].invMass;
        for (int k = g.first[b]; k < g.first[b + 1]; ++k) {
            const size_t u = size_t(g.upper[size_t(g.carried[size_t(k)])]);
            if (depth[u] > depth[b]) load[b] += load[u] / float(g.supportsOf[u]);
        }
    }
    return load;
}

// Есть ли касание подвижных тел с отношением масс не меньше ratio: без него граф не строится (дождь одинаковых кубов).
bool heavyOnLight(const PairList& list, const StepArray<BodySolverData>& data, float ratio)
{
    for (size_t i = 0; i < list.contacts.size(); ++i) {
        const float a = data[size_t(list.contacts[i].a)].invMass, b = data[size_t(list.contacts[i].b)].invMass;
        if (a > 0 && b > 0 && std::max(a, b) >= ratio * std::min(a, b)) return true;
    }
    return false;
}

} // namespace

StepArray<int> planSupports(const PairList& list, const StepArray<BodySolverData>& data, F3 up, float ratio)
{
    StepArray<int> chosen;
    if (!(ratio > 0) || !heavyOnLight(list, data, ratio)) return chosen;
    const SupportGraph g = buildGraph(list, data, up);
    StepArray<int> depth(data.size(), -1);
    const StepArray<int> queue = fromGround(g, data, depth);
    const StepArray<float> load = loads(g, data, queue, depth);
    for (const int s : queue)
        for (int k = g.first[size_t(s)]; k < g.first[size_t(s) + 1]; ++k) {
            const int i = g.carried[size_t(k)];
            const size_t u = size_t(g.upper[size_t(i)]);
            if (depth[u] <= depth[size_t(s)]) continue;
            const float upper = 1 / data[u].invMass, lower = data[size_t(s)].invMass > 0 ? 1 / data[size_t(s)].invMass : upper;
            if (load[u] >= ratio * std::min(lower, upper)) chosen.push_back(i);
        }
    return chosen;
}

// Опора — бесконечной массы: у верхнего тела гасится скорость сближения в касающихся точках, j = −vₙ / (1/m + (r×n)·I⁻¹(r×n)).
void applySupports(const PairList& list, const StepArray<int>& supports, StepArray<BodyState>& states,
                   const StepArray<BodySolverData>& data, F3 up)
{
    for (const int index : supports) {
        const ContactConstraint& c = list.contacts[size_t(index)];
        const F3 n = c.patch.normal;
        const bool upperB = n.dot(up) > 0;
        const size_t u = size_t(upperB ? c.b : c.a);
        for (int i = 0; i < c.count; ++i) {
            if (c.point(i).separation > 0) continue;
            const BodyState& a = states[size_t(c.a)];
            const BodyState& b = states[size_t(c.b)];
            const F3 rA = c.armA(i), rB = c.armB(i);
            const float approach = (b.v + b.w.cross(rB) - a.v - a.w.cross(rA)).dot(n);
            if (approach >= 0) continue;
            const F3 rn = (upperB ? rB : rA).cross(n);
            const float impulse = (upperB ? -approach : approach) / (data[u].invMass + rn.dot(data[u].inverseInertia.apply(rn)));
            states[u].v = states[u].v + (data[u].invMass * impulse) * n;
            states[u].w = states[u].w + data[u].inverseInertia.apply(rn * impulse);
        }
    }
}

} // namespace kp::boxstep
