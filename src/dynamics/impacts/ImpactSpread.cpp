#include "ImpactSpread.hpp"

#include <algorithm>

namespace kp {
namespace {

// Обходов точек. Хватает почти всегда. В куче с трением примерно у одного большого удара из десяти обходы не сходятся
// вовсе, сколько их ни делай; чтобы там не прибавилось энергии, следит limitEnergy.
constexpr int kMostRounds = 60;

// Через сколько тел удар идёт дальше. До дальних тел кучи он по-настоящему доходит ослабшим, а решатель касаний,
// который работает следом, всё равно пересчитает их вместе.
constexpr size_t kMostExplored = 16;

// Доля скорости удара: касание, которое сжимается медленнее, удар не задел, — его остановит решатель.
constexpr Real kNoticeable = Real(0.01);

} // namespace

ImpactSpread::ImpactSpread(const FlyingPairs& pairs, int firstPair, Real time, Real bounceSpeed)
    : m_pairs(pairs), m_time(time), m_bounceSpeed(bounceSpeed), m_impact(bounceSpeed) {
    const FlyingPairs::Touch touch = pairs.touchAt(pairs[size_t(firstPair)], time);
    if (touch.points.size() == 0) return;
    m_speed = touch.closingSpeed;
    addNeighbour(firstPair, touch);
    reach(0);
    for (int round = 0; round < kMostRounds; ++round) {
        m_impact.beginRound();
        sweep();
        if (m_impact.endRound()) break;
    }
    m_impact.limitEnergy();
}

// Обходит пары от места удара наружу. Пара, которую удар только что сжал, решается тут же и открывает своих соседей,
// поэтому до дальней опоры он доходит за один обход.
void ImpactSpread::sweep() {
    for (size_t i = 0; i < m_neighbours.size(); ++i) {
        if (!m_neighbours[i].isReached && isSqueezed(m_neighbours[i])) reach(i);
        if (!m_neighbours[i].isReached) continue;
        for (size_t k = m_neighbours[i].firstPoint; k < m_neighbours[i].endPoint; ++k) m_impact.solve(k);
    }
}

bool ImpactSpread::isSqueezed(const Neighbour& neighbour) const {
    for (size_t k = neighbour.firstPoint; k < neighbour.endPoint; ++k)
        if (m_impact.closingSpeed(k) > kNoticeable * m_speed) return true;
    return false;
}

// Удар дошёл до пары, и теперь через её тела он может пойти дальше.
void ImpactSpread::reach(size_t neighbour) {
    m_neighbours[neighbour].isReached = true;
    const BodyPair& pair = m_pairs[size_t(m_neighbours[neighbour].pair)];
    lookAround(pair.a);
    lookAround(pair.b);
}

void ImpactSpread::lookAround(int body) {
    Body& looking = m_bodies[placeOf(body)];
    if (looking.isExplored || !m_pairs.isMovable(body) || m_explored == kMostExplored) return;
    looking.isExplored = true;
    ++m_explored;
    for (const int pair : m_pairs.pairsOf(body)) {
        const bool isKnown = std::any_of(begin(m_neighbours), end(m_neighbours),
                                         [&](const Neighbour& neighbour) { return neighbour.pair == pair; });
        if (isKnown) continue;
        const FlyingPairs::Touch touch = m_pairs.touchAt(m_pairs[size_t(pair)], m_time);
        if (passesAtOnce(m_pairs[size_t(pair)], touch)) addNeighbour(pair, touch);
    }
}

bool ImpactSpread::passesAtOnce(const BodyPair& pair, const FlyingPairs::Touch& touch) const {
    if (touch.points.size() == 0) return false;
    return !pair.isElastic || touch.closingSpeed > m_bounceSpeed || m_pairs.isLoaded(pair);
}

void ImpactSpread::addNeighbour(int pair, const FlyingPairs::Touch& touch) {
    const int a = int(placeOf(m_pairs[size_t(pair)].a));
    const int b = int(placeOf(m_pairs[size_t(pair)].b));
    const size_t firstPoint = m_impact.pointCount();
    for (ImpactPoint point : touch.points) {
        point.a = a;
        point.b = b;
        m_impact.addPoint(point);
    }
    m_neighbours.push_back({pair, firstPoint, m_impact.pointCount(), false});
}

// Место тела в ударе; новое тело занимает следующее.
size_t ImpactSpread::placeOf(int body) {
    for (size_t place = 0; place < m_bodies.size(); ++place)
        if (m_bodies[place].number == body) return place;
    m_bodies.push_back({body, false});
    m_impact.addBody(m_pairs.bodyAt(body, m_time));
    return m_bodies.size() - 1;
}

bool ImpactSpread::isStruck(size_t i) const {
    const Vector3 change = m_impact.after(i).velocity - m_impact.before(i).velocity;
    const Vector3 spinChange = m_impact.after(i).spin - m_impact.before(i).spin;
    return change.lengthSquare() + spinChange.lengthSquare() > 0;
}

} // namespace kp
