#pragma once
// Свободный поворот тела с неравными главными моментами. Помнит момент импульса: его меняют только толчки, а угловая
// скорость каждый раз находится из него и позы. Пересчёт из скорости терял бы на каждом подшаге долю вращения вокруг
// вертикали.

#include "body/BodyState.hpp"
#include "dynamics/linkage/PointLockRow.hpp"
#include "math/LaneVectors.hpp"

namespace kp {

class GyroscopicTurn {
public:
    bool isTurning() const { return m_isTurning; }

    // Угловая скорость перед толчком, рад/с. Если тело после него поворачивается, это скорость середины подшага h, с
    // (FreeTurn::middle); перед последним толчком h = 0, и это скорость в самой позе.
    Vector3 start(Vector3 velocity, const FloatRotation& orientation, const BodySolverData& data, float h) {
        const Float3 inertia = data.principalInertia;
        if (!m_isTurning) {
            const Float3 spin = orientation.rotateInverse(toFloat(velocity));
            m_momentum = toReal(orientation.rotate(Float3{inertia.x * spin.x, inertia.y * spin.y, inertia.z * spin.z}));
            m_isTurning = true;
        }
        const Float3 momentum = orientation.rotateInverse(toFloat(m_momentum));
        const Float3 spin = orientation.rotate(
            Float3{momentum.x / inertia.x, momentum.y / inertia.y, momentum.z / inertia.z});
        m_startSpin = toReal(h > 0 ? freeTurn(spin, orientation, data, h).middle : spin);
        return m_startSpin;
    }
    Vector3 startSpin() const { return m_startSpin; }

    // Толчок состоялся: impulse — момент, который он передал телу, Н·м·с.
    void finish(Vector3 impulse) { m_momentum += impulse; }

private:
    Vector3 m_momentum;  // кг·м²/с
    Vector3 m_startSpin; // рад/с: угловая скорость до толчка
    bool m_isTurning = false;
};

} // namespace kp
