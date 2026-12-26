#pragma once
// Закон удара в одной точке — тот же, что у точного шага (exact/ContactSolver): Ньютон вдоль нормали, Кулон поперёк.
// P — импульс точки на тело b, v⁻ и v⁺ — её скорость относительно тела a до удара и после:
//   vₙ⁺ ≥ −e vₙ⁻,  Pₙ ≥ 0,   и одно из двух — равенство: толкает только точка, которая иначе не отскочила бы;
//   |Pₜ| ≤ μ Pₙ,             и если точка после удара скользит, то против трения, взятого целиком: vₜ⁺ = −α Pₜ.
//
// Импульс хранится в трёх числах: трение P₁, P₂ вдоль осей t₁, t₂ и N — нормальный импульс, который без трения дал бы
// точке ту же нормальную скорость: Pₙ = N − c₁ P₁ − c₂ P₂. В этих числах отклик точки прост:
//   скорость вдоль n    k N,
//   скорость вдоль tᵢ   k cᵢ N + sᵢ Pᵢ,
// и если закон велит точке уходить с данной скоростью, N известно сразу, а трение вдоль t₁ и t₂ находится порознь.

#include "math/Matrix3x3.hpp"
#include "memory/SmallVector.hpp"

namespace kp {

struct ImpactBody {           // тело в миг удара
    Vector3 velocity, spin;   // м/с и рад/с
    Real inverseMass = 0;     // 1/кг; ноль — тело удара не чувствует
    Matrix3x3 inverseInertia; // 1/(кг·м²), оси мира
};
using ImpactBodies = SmallVector<ImpactBody, 16>;

struct ImpactPoint {
    int a = 0, b = 0;   // тела точки: их места в ImpactBodies
    Vector3 armA, armB; // от центров масс этих тел, м
    Vector3 normal;     // от a к b, единичная
    Real friction = 0, restitution = 0;
};

class StruckPoint {
public:
    StruckPoint() = default;
    // bodies — тела до удара. Точка, которая сближается не быстрее bounceSpeed, м/с, не отскакивает.
    StruckPoint(const ImpactPoint& point, const ImpactBodies& bodies, Real bounceSpeed);

    // Находит импульс точки при нынешних импульсах остальных и передаёт поправку телам.
    void solve(ImpactBodies& bodies);

    // Импульс точки {N, P₁, P₂}, Н·с, и её податливость {k, s₁, s₂}, 1/кг: поправка импульса ΔP меняет энергию точки
    // на сумму произведений податливости и ΔP².
    const Vector3& impulse() const { return m_impulse; }
    void setImpulse(Vector3 impulse) { m_impulse = impulse; }
    const Vector3& softness() const { return m_softness; }
    // Скорость, с которой тела сближаются в точке, м/с.
    Real closingSpeed(const ImpactBodies& bodies) const { return -m_axes.rows[0].dot(velocity(bodies)); }

    // Работа импульса за удар, Дж, при доле s его величины: linear · s + square · s².
    struct Work {
        Real linear, square;
    };
    Work work(const ImpactBodies& before, const ImpactBodies& after) const;

private:
    Vector3 velocity(const ImpactBodies& bodies) const;
    Vector3 momentum(Vector3 impulse) const;
    Vector3 rubbingImpulse(Real straight, Vector3 drag);

    int m_a = 0, m_b = 0;
    Vector3 m_armA, m_armB;
    Real m_friction = 0;
    Real m_leaving = 0; // e |vₙ⁻|, м/с: с такой скоростью точка должна уходить

    Matrix3x3 m_axes;   // строки: n, t₁, t₂
    Vector3 m_softness; // {k, s₁, s₂}, 1/кг
    Vector3 m_coupling; // {0, c₁, c₂}, доли
    Vector3 m_impulse;  // {N, P₁, P₂}, Н·с
    Real m_slip = 0;    // α, 1/кг; хранится между обходами: искать от прежнего значения быстрее
};

} // namespace kp
