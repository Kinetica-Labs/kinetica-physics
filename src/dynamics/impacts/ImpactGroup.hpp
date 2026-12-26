#pragma once
// Удар: мгновенный обмен импульсами во всех точках группы тел, с отскоком и трением (StruckPoint). Позы тел за удар
// не меняются. Группа может расти, пока удар считается; кого он достаёт, решает ImpactSpread.

#include "StruckPoint.hpp"

namespace kp {

class ImpactGroup {
public:
    explicit ImpactGroup(Real bounceSpeed) : m_bounceSpeed(bounceSpeed) {}

    // Место тела или точки в группе — по порядку добавления.
    void addBody(const ImpactBody& body);
    void addPoint(const ImpactPoint& point);
    size_t pointCount() const { return m_points.size(); }

    // Один обход: beginRound, solve у каждой точки, до которой удар дошёл, endRound. Ответ endRound — решён ли удар.
    void beginRound();
    void solve(size_t point) { m_points[point].solve(m_after); }
    bool endRound();
    // Отбирает энергию, если отскок вместе с трением её прибавил.
    void limitEnergy();

    // Скорость, с которой тела сближаются в точке, м/с.
    Real closingSpeed(size_t point) const { return m_points[point].closingSpeed(m_after); }
    const ImpactBody& before(size_t body) const { return m_before[body]; }
    const ImpactBody& after(size_t body) const { return m_after[body]; }

private:
    struct Motion {
        Vector3 velocity, spin;
    };
    struct Round { // что было в конце обхода
        SmallVector<Vector3, 32> impulses;
        SmallVector<Vector3, 32> corrections; // насколько обход изменил импульсы
        SmallVector<Motion, 16> motions;
    };
    static constexpr size_t kMemory = 3; // обходов
    Real remember();
    void mixRounds();

    Real m_bounceSpeed;                    // м/с
    ImpactBodies m_before, m_after;        // до удара и при нынешних импульсах
    SmallVector<StruckPoint, 32> m_points; // от места удара наружу
    SmallVector<Vector3, 32> m_start;      // импульсы точек в начале обхода, Н·с

    Round m_rounds[kMemory];                    // последние обходы по кругу
    size_t m_last = 0;                          // место последнего
    size_t m_known = 0;                         // сколько из них годится для смеси
    Real m_products[kMemory][kMemory] = {};     // скалярные произведения их поправок, Дж
    Real m_lastEnergy = 0, m_largestEnergy = 0; // последней поправки и наибольшей, Дж
};

} // namespace kp
