#pragma once
// Один удар и все тела, до которых он доходит сразу. Начинается с одной пары, а дальше идёт через те касания, которые
// сжимает, если касание
//   — неупругое: два тела принимают удар вместе, как одно;
//   — держит груз: ящик, стоящий на полу, отбивает мяч, как сам пол;
//   — само бьёт в этот же миг.
// Упругое касание без груза удар сразу не пропускает: соседнее тело получит его следующим ударом в тот же миг. Так
// удар проходит ряд шаров, и маятник Ньютона отпускает один крайний. Решённые разом, шары слиплись бы.

#include "FlyingPairs.hpp"
#include "ImpactGroup.hpp"

namespace kp {

class ImpactSpread {
public:
    // Удар пары firstPair в миг time, с от начала кадра. Точки, которые сближаются не быстрее bounceSpeed, м/с, не
    // отскакивают.
    ImpactSpread(const FlyingPairs& pairs, int firstPair, Real time, Real bounceSpeed);

    // Тела удара и их скорости после него. Среди тел есть и такие, до которых удар не дошёл.
    size_t size() const { return m_bodies.size(); }
    int body(size_t i) const { return m_bodies[i].number; }
    const ImpactBody& after(size_t i) const { return m_impact.after(i); }
    bool isStruck(size_t i) const;

private:
    struct Body {
        int number; // тела мира
        bool isExplored;
    };
    struct Neighbour { // пара, до которой удар дошёл или может дойти
        int pair;
        size_t firstPoint, endPoint; // её точки в m_impact
        bool isReached;
    };
    void addNeighbour(int pair, const FlyingPairs::Touch& touch);
    size_t placeOf(int body);
    void reach(size_t neighbour);
    void lookAround(int body);
    bool passesAtOnce(const BodyPair& pair, const FlyingPairs::Touch& touch) const;
    void sweep();
    bool isSqueezed(const Neighbour& neighbour) const;

    const FlyingPairs& m_pairs;
    const Real m_time, m_bounceSpeed;
    Real m_speed = 0; // скорость удара, м/с
    ImpactGroup m_impact;
    SmallVector<Body, 16> m_bodies; // в том же порядке, что в m_impact
    SmallVector<Neighbour, 32> m_neighbours;
    size_t m_explored = 0; // тел, чьи соседи уже известны
};

} // namespace kp
