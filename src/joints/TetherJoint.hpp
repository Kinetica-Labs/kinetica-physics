#pragma once
// Упругая привязь: точки двух тел стянуты пружиной с демпфером, повороты свободны. Так тело тянут
// мышью: жёсткая связь с рукой рвала бы стопки и проталкивала тело сквозь стены, пружина тянет с
// конечной силой. Отпущенная привязь (жёсткость и затухание нулевые) ничего не держит.

#include "joints/Joint.hpp"

#include <limits>

namespace kp {

class TetherJoint final : public Joint {
public:
    Real stiffness = 0; // Н/м
    Real damping = 0;   // Н·с/м
    // Н: сильнее привязь не тянет. Натянутая до предела, она на весь этот шаг становится мягче во столько раз, во
    // сколько её сила больше предела, поэтому за шаг сила отходит от предела на долю пройденного за него пути.
    Real maxForce = std::numeric_limits<Real>::infinity();

    // pointA и pointB — точки тел в мире, которые привязь стягивает.
    TetherJoint(int a, const Body& bodyA, int b, const Body& bodyB, Vector3 pointA, Vector3 pointB, Real stiffness,
                Real damping);
    // Жёсткость и затухание на этом шаге, с учётом предела силы.
    Real activeStiffness() const { return m_yield * stiffness; }
    Real activeDamping() const { return m_yield * damping; }
    // Н: с какой силой привязь тянула в начале шага.
    Real tension() const { return m_tension; }

    void prepareStep(const std::vector<Body>& bodies, Real dt) override;
    // Привязь стягивает тела, которые друг друга не касаются: столкновений она не отменяет.
    bool collides() const override { return true; }
    std::optional<LineLock> lineLock() const override { return holds() ? std::optional(LineLock::pull) : std::nullopt; }
    bool pushes() const override { return stiffness > 0; }
    bool holds() const override { return stiffness > 0 || damping > 0; }

protected:
    void build(const Motion& motion, std::vector<Bond>& bonds) const override;

private:
    Real m_yield = 1;   // доля жёсткости, которую оставляет предел силы
    Real m_tension = 0; // Н
};

} // namespace kp
