#pragma once
// Один круг проксимального метода на острове:
//
//   v = argmin ½ |v − v₀|²_M + Σ |P_K(λ₀ − ρ (J v + b))|² / 2ρ
//
// λ₀ и b — start и aim точек. Сначала прямо-двойственный метод Ньютона (Alart, Curnier 1991): импульсы точек — свои неизвестные, и точки
// меняют своё дело все разом. Сходимость его не обещана; не сошёлся — метод Ньютона с точным поиском вдоль шага (Castro и др. 2022,
// arXiv:2110.10107): цель выпукла, и она убывает с каждым шагом.

#include <dynamics/time_stepping/ConeSystem.h>

namespace kp {

class ConeRound {
public:
    using Twist = ConeSystem::Twist;
    explicit ConeRound(ConeSystem& system) : m_system(system) {}

    // Нарушение закона, с которого круг начинается, и скорости острова, м/с: точнее их долей круг не решается. quiet — покой: решать
    // грубее, но сделать хотя бы один шаг.
    void require(Real wrong, Real scale, bool quiet);
    Real enough() const { return m_enough; } // м/с
    Real left() const { return m_left; }     // остаток решённого круга, м/с
    void begin() { m_start = m_system.velocity; } // v₀ — скорости острова; скорости точек и первый взгляд на λ₀ уже есть
    void restart();           // от v₀ заново: скорости точек и первый взгляд
    // Готовый ответ found нарушает закон меньше чем на wrong, м/с.
    bool nearer(Real wrong) const;
    // От готового ответа, если held, — иначе от λ₀ и v₀; false — не сошёлся за most шагов.
    bool leap(int most, bool held);
    void descend(int most);
    // Импульсы — точкам, скорости — точно по ним, и что каждая точка делает; ответ — ни одна не скользит. share — доля подшага у толчка.
    bool settle(Real share);

    int steps = 0; // шагов Ньютона; обнуляет вызывающий

private:
    void collect();
    Real resume();
    Real gather();
    Real advance(bool shared);
    Real portion() const;
    void step();
    Real slope(Real part);
    Real search(Real first, Real whole);
    void lower();

    ConeSystem& m_system;
    StepArray<Twist> m_start;              // v₀
    StepArray<Twist> m_force, m_against;   // Jᵀ (λ − λ₀) и антиградиент цели
    Real m_wrong = 0;                      // нарушение, с которого круг начался, м/с
    Real m_left = 0, m_enough = 0;         // остаток круга и остаток, с которым он решён, м/с
    Real m_linear = 0, m_square = 0;       // производная ½ |v − v₀|²_M вдоль шага: m_linear + part · m_square
    bool m_sure = false;                   // хотя бы один шаг
    bool m_apart = false;                  // прыжки разошлись дальше начала
};

} // namespace kp
