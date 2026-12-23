#include "FrameEnd.h"
#include "threads/ColorPass.h"

#include <algorithm>
#include <functional>
#include <utility>

namespace kp::boxstep {
namespace {

template<class Act> void eachBody(SolverTask* task, FrameStage stage, size_t count, const Act& act)
{
    ColorPass{task}.run(stage, count, kParallelFinalize, kFinalizeGrain, [&](size_t begin, size_t end) {
        for (size_t i = begin; i < end; ++i) act(i);
    });
}

Quaternion turnOf(const BodyState& state)
{
    const auto turn = state.deltaRotation;
    return {turn.w, turn.v.x, turn.v.y, turn.v.z};
}

constexpr Real kGive = 0.00125; // м, четверть B3_LINEAR_SLOP: меньшее схождение соседей — не повод останавливать
using Stop = std::pair<Real, int>; // доля кадра и остановленное тело

// Сдвиг точки тела вдоль направления за кадр, м; плечо — в осях мира начала кадра.
float shiftAlong(F3 direction, const BodyState& state, F3 arm)
{
    return direction.dot(state.deltaPosition) + direction.dot(state.deltaRotation.rotate(arm) - arm);
}

} // namespace

// Медленное тело — сразу в Body, у быстрого сначала проверяется путь. Проверка читает позу своего тела и неизменяемые прокси
// соседей; фильтры, массы и заданные скорости publish не меняет.
void FrameEnd::run() const
{
    StepArray<unsigned char> fast(bodies.size(), 0);
    StepArray<Obstacle> kind(bodies.size());
    eachBody(list.task, FrameStage::finalize, bodies.size(), [&](size_t i) {
        const Vector3 move = list.data[i].moving ? real(states[i].deltaPosition) : Vector3{};
        kind[i] = geometry.obstacle(int(i), move);
        if (!list.data[i].moving) return;
        fast[i] = list.data[i].dynamic && geometry.fast(int(i), bodies[i], move, turnOf(states[i]));
        if (!fast[i]) publish(bodies[i], states[i]);
    });
    StepArray<int> swept;
    for (size_t i = 0; i < fast.size(); ++i)
        if (fast[i]) swept.push_back(int(i));
    if (swept.empty()) return;
    StepArray<Real> fraction = fractions(swept, fast, kind);
    eachBody(list.task, FrameStage::settle, swept.size(), [&](size_t k) {
        const size_t i = size_t(swept[k]);
        if (fraction[i] < 1) restrictMotion(states[i], float(fraction[i]), gravityDt);
        publish(bodies[i], states[i]);
    });
}

// Доля кадра до удара у каждого быстрого тела; у остальных — единица.
StepArray<Real> FrameEnd::fractions(const StepArray<int>& swept, const StepArray<unsigned char>& fast, const StepArray<Obstacle>& kind) const
{
    StepArray<int> first(bodies.size() + 1, int(list.edges.size())); // касания идут по возрастанию пар тел
    for (size_t c = list.edges.size(); c-- > 0;) first[size_t(list.edges[c].a)] = int(c);
    for (size_t i = bodies.size(); i-- > 0;) first[i] = std::min(first[i], first[i + 1]);
    const StepArray<unsigned char> branches = geometry.obstacleBranches(kind.data());
    const ShapePairSearch::Obstacles obstacles{kind.data(), list.edges.data(), first.data(), branches.data()};
    StepArray<Real> fraction(bodies.size(), 1);
    eachBody(list.task, FrameStage::sweep, swept.size(), [&](size_t k) {
        const size_t i = size_t(swept[k]);
        fraction[i] = geometry.sweepFraction(int(i), real(states[i].deltaPosition), turnOf(states[i]), obstacles);
    });
    stopNeighbours(fraction, fast);
    return fraction;
}

// Доля кадра, до которой сосед вправе пройти, когда тело stopped остановилось на доле at: точки касания не сойдутся глубже, чем в
// начале или в конце кадра, больше чем на kGive. Равные доли годятся всегда — зазор на общем пути лежит между своими концами, —
// поэтому ответ не меньше at.
Real FrameEnd::reach(const Contact& contact, int stopped, Real at) const
{
    const bool first = contact.a() == stopped;
    const F3 away = (first ? 1.0f : -1.0f) * contact.normal; // от остановленного тела к соседу
    const BodyState &held = states[size_t(stopped)], &moving = states[size_t(first ? contact.b() : contact.a())];
    Real limit = 1;
    for (size_t i = 0; i < contact.count; ++i) {
        const PointInput<float>& point = contact.points[i];
        const Real back = shiftAlong(away, held, first ? point.a : point.b), closer = -shiftAlong(away, moving, first ? point.b : point.a);
        if (!(closer > 0)) continue;
        const Real start = point.separation, deepest = std::min({Real(0), start, start - closer - back});
        limit = std::min(limit, (start - deepest + kGive - at * back) / closer);
    }
    return std::max(at, limit);
}

// Остановленное тело — препятствие для соседей: идущий в него останавливается не позже, чем вошёл бы глубже касания, сочленённый — в
// тот же миг. Доля соседа не меньше доли остановившего, поэтому тело с наименьшей долей окончательно (Dijkstra 1959), а ответ —
// наибольшие допустимые доли — от порядка обхода не зависит.
void FrameEnd::stopNeighbours(StepArray<Real>& fraction, const StepArray<unsigned char>& fast) const
{
    StepArray<Stop> stops;
    for (size_t i = 0; i < fraction.size(); ++i)
        if (fraction[i] < 1) stops.push_back({fraction[i], int(i)});
    if (stops.empty()) return;
    const Links links = fastLinks(fast);
    std::make_heap(stops.begin(), stops.end(), std::greater<>{});
    while (!stops.empty()) {
        std::pop_heap(stops.begin(), stops.end(), std::greater<>{});
        const auto [at, body] = stops.back();
        stops.pop_back();
        if (at > fraction[size_t(body)]) continue; // тело уже остановлено раньше
        for (int end = links.first[size_t(body)]; end >= 0; end = links.next[size_t(end)]) {
            const size_t c = size_t(end) / 2;
            const bool contact = c < list.edges.size();
            const int a = contact ? list.edges[c].a : joints[c - list.edges.size()].a, b = contact ? list.edges[c].b : joints[c - list.edges.size()].b;
            const int other = end % 2 ? a : b;
            if (!(at < fraction[size_t(other)])) continue;
            const Real limit = contact ? reach(list.contacts[c], body, at) : at;
            if (!(limit < fraction[size_t(other)])) continue;
            fraction[size_t(other)] = limit;
            stops.push_back({limit, other});
            std::push_heap(stops.begin(), stops.end(), std::greater<>{});
        }
    }
}

// Касания и сочленения между быстрыми телами.
FrameEnd::Links FrameEnd::fastLinks(const StepArray<unsigned char>& fast) const
{
    const size_t contacts = list.edges.size();
    Links links{StepArray<int>(fast.size(), -1), StepArray<int>(2 * (contacts + joints.size()))};
    const auto link = [&](size_t c, int a, int b) {
        if (!fast[size_t(a)] || !fast[size_t(b)]) return;
        links.next[2 * c] = std::exchange(links.first[size_t(a)], int(2 * c));
        links.next[2 * c + 1] = std::exchange(links.first[size_t(b)], int(2 * c + 1));
    };
    for (size_t c = 0; c < contacts; ++c) link(c, list.edges[c].a, list.edges[c].b);
    for (size_t j = 0; j < joints.size(); ++j) link(contacts + j, joints[j].a, joints[j].b);
    return links;
}

} // namespace kp::boxstep
