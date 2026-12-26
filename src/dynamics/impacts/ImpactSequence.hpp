#pragma once
// Удары кадра по порядку времени. Между ударами тела летят свободно, поэтому для каждой пары заранее известно,
// когда она встретится (FlyingPairs). Самая ранняя встреча — первый удар (ImpactSpread): он меняет полёт тел, и
// встречи их пар предсказываются заново.
//
// Так считают столкновения твёрдых шаров (Alder, Wainwright, J. Chem. Phys. 31, 1959). Предсказание, сделанное до
// чужого удара по одному из тел, из очереди не вынимается: на нём устаревшая отметка (Lubachevsky, J. Comput. Phys.
// 94, 1991).

#include "FlyingPairs.hpp"

namespace kp {

class ImpactSequence {
public:
    // Бьёт упругие пары, которые за кадр встретятся быстрее step.bounceSpeed; ударов — не больше step.impactSweeps
    // на пару.
    explicit ImpactSequence(const FlyingPairs::Frame& frame);

    bool isStruck(size_t body) const { return m_strikes[body] > 0; }
    const FlyingPairs& flying() const { return m_pairs; } // полёт после всех ударов

private:
    struct Meeting { // пара встретится в миг time; stamp — ударов по её телам к мигу предсказания
        Real time;
        int pair, stamp;
        // Куча стандартной библиотеки держит сверху наибольший: здесь это самая ранняя встреча.
        bool operator<(const Meeting& other) const {
            return time != other.time ? time > other.time : pair > other.pair;
        }
    };
    int stampOf(const BodyPair& pair) const { return m_strikes[size_t(pair.a)] + m_strikes[size_t(pair.b)]; }
    void predict(int pair, Real now);
    Meeting takeEarliest();
    void strike(int pair, Real time);

    const Real m_bounceSpeed; // м/с
    FlyingPairs m_pairs;
    StepArray<int> m_strikes;      // по телам: сколько ударов тело приняло
    StepArray<int> m_lastStamp;    // по парам: отметка последнего предсказания; −1 — его не было
    StepArray<Meeting> m_meetings; // куча
};

} // namespace kp
