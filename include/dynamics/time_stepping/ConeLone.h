#pragma once
// Одно тело на опоре без массы: метод Ньютона сразу с законом Кулона (Alart, Curnier 1991), предел трения — μ на нынешнюю опору. ConeRound
// берёт его из прошлого круга, чтобы матрица острова была симметричной, и кругов нужно несколько; здесь она 6 × 6, и симметрия ни к чему.

#include <dynamics/time_stepping/ConeSystem.h>

namespace kp {

class ConeLone {
public:
    using Twist = ConeSystem::Twist;
    explicit ConeLone(ConeSystem& system) : m_system(system) {}
    // К закону с точностью enough, м/с, от импульсов held и скоростей along точек; from — скорости тела при импульсах start. false — не сошёлся:
    // held, along и скорости тела испорчены.
    bool solve(const Twist& from, Real enough);
    // Импульсы — точкам, скорости — точно по ним, и что каждая точка делает; ответ — ни одна не скользит. share — доля подшага у толчка.
    bool settle(const Twist& from, Real share);

private:
    // Чем точки записи отвечают на скорость: производная ответа — единица у держащей, along g eᵀ + across h hᵀ у скользящей,
    // g = (1, μ c, μ s), e = (1, right c, right s): у стоявшей до толчка точки закон — конус (Моро), и они равны; h — поперёк.
    struct Reply {
        Lanes3 wish; // чего точкам не хватает до закона, Н·с; затем — правая часть шага
        Lanes c{}, s{}, right{}, along{}, across{};
        bool slides = false;
    };
    struct Equations;

    Lanes look(size_t patch);
    void add(size_t patch, Equations& to);
    void step(const Twist& from);

    ConeSystem& m_system;
    StepArray<Reply> m_replies; // по записям
    Real m_enough = 0;          // м/с
    Real m_give = 0;            // m/ρ в матрице шага
};

} // namespace kp
