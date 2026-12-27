// Конец кадра основного шага (FrameEnd.hpp). Медленные тела записываются в Body сразу. У быстрых путь
// проверяется на удар, и найденная доля кадра укорачивает движение (restrictMotion). Остановленное тело само
// становится препятствием для соседей, и их доли пересчитываются от меньших к большим (Dijkstra 1959).

#include "FrameEnd.hpp"
#include "collision/BodyPath.hpp"
#include "math/DisjointSets.hpp"
#include "threads/FrameScheduler.hpp"

#include <algorithm>
#include <functional>
#include <limits>
#include <utility>

namespace kp {
namespace {

// м: на столько сосед остановленного тела вправе зайти глубже, чем были тела в начале или в конце кадра.
constexpr Real kOverlapAllowance = Real(0.25) * kLinearSlop;
// Сколько тел подряд останавливается вслед за летящим следом (stopFollowers).
constexpr int kFollowerReach = 4;
constexpr int kWholeChain = std::numeric_limits<int>::max();
using Stop = std::pair<Real, int>; // доля кадра и остановленное тело

template<class Act> void eachBody(FrameScheduler* task, FrameStage stage, size_t count, const Act& act) {
    StageRunner{task}.run(stage, count, kParallelFinalize, kFinalizeGrain, [&](size_t begin, size_t end) {
        for (size_t i = begin; i < end; ++i) act(i);
    });
}

// Сдвиг точки тела вдоль направления за кадр, м; плечо — в осях мира начала кадра.
float shiftAlong(Float3 direction, const BodyState& state, Float3 arm) {
    return direction.dot(state.deltaPosition) + direction.dot(state.deltaRotation.rotate(arm) - arm);
}

} // namespace

// Тела обходятся по потокам: проверка пути читает позу только своего тела и неизменяемые прокси соседей, а
// фильтры, массы и заданные скорости writeToBody не меняет.
void FrameEnd::run() const {
    StepArray<unsigned char> isFast(bodies.size(), 0);
    StepArray<Obstacle> obstacleKinds(bodies.size());
    StepArray<BodyMove> moves(bodies.size());
    writeSlowBodies(isFast, obstacleKinds, moves);

    StepArray<int> fastBodies;
    for (size_t i = 0; i < isFast.size(); ++i)
        if (isFast[i]) fastBodies.push_back(int(i));
    if (fastBodies.empty()) return;

    const StepArray<Real> fraction = impactFractions(fastBodies, isFast, obstacleKinds, moves);
    eachBody(contactList.scheduler, FrameStage::Truncate, fastBodies.size(), [&](size_t k) {
        const size_t i = size_t(fastBodies[k]);
        if (fraction[i] < 1)
            restrictMotion(states[i], contactList.bodyData[i], bodies[i], float(fraction[i]), gravityDt);
        writeToBody(bodies[i], states[i]);
    });
}

// Чем каждое тело служит чужим путям и какие тела быстры. Медленное тело сразу записывается в Body.
void FrameEnd::writeSlowBodies(StepArray<unsigned char>& isFast, StepArray<Obstacle>& obstacleKinds,
                               StepArray<BodyMove>& moves) const {
    eachBody(contactList.scheduler, FrameStage::Finalize, bodies.size(), [&](size_t i) {
        const bool isMovable = contactList.bodyData[i].isMovable;
        const Vector3 move = isMovable ? toReal(states[i].deltaPosition) : Vector3{};
        obstacleKinds[i] = contactSearch.obstacle(int(i), move);
        if (!isMovable) return;

        moves[i] = contactSearch.moveOf(int(i), bodies[i], move, turnOf(states[i]));
        isFast[i] = contactList.bodyData[i].isDynamic && contactSearch.isFast(int(i), moves[i]);
        if (!isFast[i]) writeToBody(bodies[i], states[i]);
    });
}

// Доля кадра до удара у каждого быстрого тела; у остальных — единица.
StepArray<Real> FrameEnd::impactFractions(const StepArray<int>& fastBodies, const StepArray<unsigned char>& isFast,
                                          const StepArray<Obstacle>& obstacleKinds,
                                          const StepArray<BodyMove>& moves) const {
    const StepArray<int> first = firstContactOfBodies();
    const StepArray<unsigned char> branches = contactSearch.obstacleBranches(obstacleKinds.data());
    const StepArray<int> mechanisms = mechanismOfBodies();
    const ContactSearch::Obstacles obstacles{obstacleKinds.data(), contactList.edges.data(), first.data(),
                                             branches.data(), moves.data(),
                                             mechanisms.empty() ? nullptr : mechanisms.data()};

    StepArray<Real> fraction(bodies.size(), 1);
    eachBody(contactList.scheduler, FrameStage::Sweep, fastBodies.size(), [&](size_t k) {
        const size_t i = size_t(fastBodies[k]);
        fraction[i] = contactSearch.sweepFraction(int(i), toReal(states[i].deltaPosition), turnOf(states[i]),
                                                  obstacles);
    });
    stopNeighbours(fraction, isFast, kWholeChain);
    stopFollowers(fraction, fastBodies, isFast, obstacles, moves);
    return fraction;
}

// Быстрое тело меряет свой путь против полного пути соседа. Если соседа остановили раньше, летящий следом вошёл бы в
// него: касания между ними нет, пока оба летят вместе. Поэтому пути проверяются ещё раз, против остановленных.
// Летящий следом останавливает и тех, кто его касается, но не дальше kFollowerReach тел. Иначе весь падающий столбик на
// целый кадр повисал бы в воздухе, стоит его нижнему кубу коснуться пола. А если не останавливать соседей совсем, они
// войдут в остановленного.
void FrameEnd::stopFollowers(StepArray<Real>& fraction, const StepArray<int>& fastBodies,
                             const StepArray<unsigned char>& isFast, ContactSearch::Obstacles obstacles,
                             const StepArray<BodyMove>& moves) const {
    StepArray<Obstacle> stopped(fraction.size(), Obstacle::None);
    StepArray<BodyMove> shortened = moves;
    bool hasStopped = false;
    for (const int body : fastBodies) {
        const size_t i = size_t(body);
        if (!(fraction[i] < 1)) continue;
        shortened[i] = {fraction[i] * moves[i].delta, fraction[i] * moves[i].turnReach};
        stopped[i] = Obstacle::Fast;
        hasStopped = true;
    }
    if (!hasStopped) return;

    const StepArray<unsigned char> branches = contactSearch.obstacleBranches(stopped.data());
    obstacles.kindOfBody = stopped.data();
    obstacles.branches = branches.data();
    obstacles.moveOfBody = shortened.data();
    eachBody(contactList.scheduler, FrameStage::Sweep, fastBodies.size(), [&](size_t k) {
        const size_t i = size_t(fastBodies[k]);
        const Real share = contactSearch.sweepFraction(int(i), toReal(states[i].deltaPosition), turnOf(states[i]),
                                                       obstacles);
        fraction[i] = std::min(fraction[i], share);
    });
    stopNeighbours(fraction, isFast, kFollowerReach);
}

// Группы тел, связанных сочленениями; пусто, если сочленений нет.
StepArray<int> FrameEnd::mechanismOfBodies() const {
    if (joints.size() == 0) return {};
    DisjointSets groups(bodies.size());
    for (const Joint& joint : joints)
        if (joint.holds() && contactList.bodyData[joint.a].isDynamic && contactList.bodyData[joint.b].isDynamic)
            groups.unite(joint.a, joint.b);
    return groups.roots();
}

// Место первого касания каждого тела среди тех, где оно a, и в конце — число касаний. Касания идут по
// возрастанию пар тел, поэтому касания тела лежат подряд.
StepArray<int> FrameEnd::firstContactOfBodies() const {
    StepArray<int> first(bodies.size() + 1, int(contactList.edges.size()));
    for (size_t c = contactList.edges.size(); c-- > 0;) first[contactList.edges[c].a] = int(c);
    for (size_t i = bodies.size(); i-- > 0;) first[i] = std::min(first[i], first[i + 1]);
    return first;
}

// Остановленное тело — препятствие для соседей: идущий в него останавливается не позже, чем вошёл бы глубже
// касания, сочленённый — в тот же миг. Доля соседа не меньше доли остановившего, поэтому тело с наименьшей
// долей окончательно (Dijkstra 1959), а ответ — наибольшие допустимые доли — от порядка обхода не зависит.
// Дальше reach тел остановка не идёт; порядок обхода тогда задают доля и номер тела, а не потоки.
void FrameEnd::stopNeighbours(StepArray<Real>& fraction, const StepArray<unsigned char>& isFast, int reach) const {
    StepArray<Stop> stops;
    for (size_t i = 0; i < fraction.size(); ++i)
        if (fraction[i] < 1) stops.push_back({fraction[i], int(i)});
    if (stops.empty()) return;

    const Links links = fastLinks(isFast);
    StepArray<int> distance(fraction.size(), 0); // сколько тел до того, с кого началась остановка
    std::make_heap(stops.begin(), stops.end(), std::greater<>{});
    while (!stops.empty()) {
        std::pop_heap(stops.begin(), stops.end(), std::greater<>{});
        const auto [at, body] = stops.back();
        stops.pop_back();
        if (at > fraction[size_t(body)]) continue; // тело уже остановлено раньше
        if (distance[size_t(body)] >= reach) continue;

        for (int linkEnd = links.first[size_t(body)]; linkEnd >= 0; linkEnd = links.next[linkEnd]) {
            const int other = bodyAtOtherEnd(linkEnd);
            if (!(at < fraction[other])) continue;
            const size_t c = size_t(linkEnd) / 2;
            const Real limit = c < contactList.edges.size() ? allowedFraction(contactList.contacts[c], body, at) : at;
            if (!(limit < fraction[other])) continue;

            fraction[other] = limit;
            distance[other] = distance[size_t(body)] + 1;
            stops.push_back({limit, other});
            std::push_heap(stops.begin(), stops.end(), std::greater<>{});
        }
    }
}

// Касания и сочленения между быстрыми телами.
FrameEnd::Links FrameEnd::fastLinks(const StepArray<unsigned char>& isFast) const {
    const size_t contacts = contactList.edges.size();
    Links links{StepArray<int>(isFast.size(), -1), StepArray<int>(2 * (contacts + joints.size()))};
    const auto link = [&](size_t c, int a, int b) {
        if (!isFast[a] || !isFast[b]) return;
        links.next[2 * c] = std::exchange(links.first[a], int(2 * c));
        links.next[2 * c + 1] = std::exchange(links.first[b], int(2 * c + 1));
    };
    for (size_t c = 0; c < contacts; ++c) link(c, contactList.edges[c].a, contactList.edges[c].b);
    for (size_t j = 0; j < joints.size(); ++j) link(contacts + j, joints[j].a, joints[j].b);
    return links;
}

// Тело на другом конце связи: касания или сочленения.
int FrameEnd::bodyAtOtherEnd(int linkEnd) const {
    const size_t c = size_t(linkEnd) / 2;
    const bool isContact = c < contactList.edges.size();
    const int a = isContact ? contactList.edges[c].a : joints[c - contactList.edges.size()].a;
    const int b = isContact ? contactList.edges[c].b : joints[c - contactList.edges.size()].b;
    return linkEnd % 2 ? a : b;
}

// Доля кадра, до которой сосед вправе идти, когда тело stopped остановилось на доле at: точки касания не
// должны сойтись глубже, чем были в начале или в конце кадра, больше чем на kOverlapAllowance. Ответ не
// меньше at: при равных долях зазор на общем пути лежит между своими концами.
Real FrameEnd::allowedFraction(const Contact& contact, int stopped, Real at) const {
    const bool isFirst = contact.a() == stopped;
    const Float3 away = (isFirst ? 1.0f : -1.0f) * contact.normal; // от остановленного тела к соседу
    const BodyState& stoppedState = states[stopped];
    const BodyState& neighbourState = states[isFirst ? contact.b() : contact.a()];

    Real limit = 1;
    for (size_t i = 0; i < contact.pointCount; ++i) {
        const PointInput<float>& point = contact.points[i];
        const Real stoppedShift = shiftAlong(away, stoppedState, isFirst ? point.armA : point.armB);
        const Real closing = -shiftAlong(away, neighbourState, isFirst ? point.armB : point.armA);
        if (!(closing > 0)) continue;

        const Real start = point.separation;
        const Real deepest = std::min({Real(0), start, start - closing - stoppedShift});
        limit = std::min(limit, (start - deepest + kOverlapAllowance - at * stoppedShift) / closing);
    }
    return std::max(at, limit);
}

} // namespace kp
