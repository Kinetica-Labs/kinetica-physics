#pragma once
// Трение пары тел в центре площадки контакта: сила в касательной плоскости в пределах μ Σ λ и момент
// вокруг нормали в пределах μ Σ λ r (r — плечо точки до центра), затем трение качения
// (RollingFriction). Сила одна на пару, а не по точкам — так же у Box3D, Jolt и ReactPhysics3D:
// накопленный импульс переживает смену состава точек.
#include <dynamics/time_stepping/RollingFriction.h>
#include <dynamics/time_stepping/SolverBody.h>
#include <math/Matrix2x2.h>

namespace kp {

// Место касания едет вместе с телами: за точкой тела, лежащего на грани другого, у круглого тела — за его ядром. shareB — доля
// тела b в этом движении: 1 — место едет с ним, 0 — с телом a.
template<class V, class T> struct TouchMotion {
    V armA, armB; // плечи точек двух тел, за которыми едет место касания, м
    T shareB;
    // На сколько изменится скольжение тела b по телу a за time секунд, м/с.
    template<class Body> V slipChange(const Body& a, const Body& b, T time) const {
        const V withA = a.v + a.w.cross(armA), touch = withA + shareB * (b.v + b.w.cross(armB) - withA);
        return time * (b.w.cross(touch - b.v) - a.w.cross(touch - a.v));
    }
};

class CentreFriction {
public:
    // Оси контакта и плечи его центра от центров масс тел — нынешние.
    struct Frame {
        Vector3 normal, tangent1, tangent2, centreA, centreB;
        Vector3 ahead{}; // насколько скольжение сейчас больше, чем в середине подшага, м/с (TouchMotion)
        // Скольжение тела b по телу a в середине подшага: вращающаяся опора везёт груз по хорде своей дуги; касательная в конце
        // дуги уносила бы его от оси.
        Vector3 slip(const SolverBody& a, const SolverBody& b) const { return b.v + b.w.cross(centreB) - a.v - a.w.cross(centreA) - ahead; }
    };
    // Накопленное с прошлого шага: импульс трения, мир, и момент вокруг нормали.
    struct Carried {
        Vector3 rubbed;
        Real twist = 0;
    };
    Real coefficient = 0; // μ пары
    // Отклик тел в центре площадки: обратная матрица 2 × 2 в касательной плоскости и обратный отклик
    // вращения вокруг нормали.
    void prepare(const SolverBody& a, const SolverBody& b, const Frame& at, const Carried& carried);
    void warmStart(SolverBody& a, SolverBody& b, const Frame& at) const;
    // load — сумма нормальных импульсов точек, leverLoad — сумма их произведений на плечо до центра.
    void solve(SolverBody& a, SolverBody& b, const Frame& at, Real load, Real leverLoad, Real rollingArm);
    // Поправка найденных импульсов: касательного, по двум осям at, и момента вокруг нормали.
    void add(SolverBody& a, SolverBody& b, const Frame& at, Vector2 rub, Real twist);
    // Ни силы трения, ни момента, ни качения не накоплено: тёплый старт и проход трения при нулевой нагрузке ничего не меняют.
    bool idle() const { return m_rub.x == 0 && m_rub.y == 0 && m_twistImpulse == 0 && !m_rolling.hasImpulse(); }
    Carried carried(const Frame& at) const { return {m_rub.x * at.tangent1 + m_rub.y * at.tangent2, m_twistImpulse}; }

private:
    friend class CoupledFriction;
    template<int Width> friend struct SpringPacket;
    void solveTwist(SolverBody& a, SolverBody& b, const Frame& at, Real leverLoad);
    void setTangent(SolverBody& a, SolverBody& b, const Frame& at, Vector2 rub, Real load);
    Matrix2x2 m_tangentMass; // обратная матрица отклика трения в центре
    Real m_twistMass = 0;
    Vector2 m_rub; // накопленный импульс трения вдоль двух касательных
    Real m_twistImpulse = 0;
    RollingFriction m_rolling;
};

} // namespace kp
