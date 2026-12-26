#include "ConePushOut.hpp"
#include "ConeMath.hpp"

#include <algorithm>

namespace kp {

// Скорости сдвига наименьшей энергии ½ |v|²_M, при которых глубокие точки доходят до поверхности. Трения
// здесь нет: сдвиг исправляет позы, а не движение, и трение на стенках клина не дало бы телам разойтись.
// Точки решаются вместе, а не по одной: сдвинутое тело входит в соседние, и куча качается без конца. Прочим
// точкам разрешено лишь не входить глубже, а не стоять на месте: иначе малая глубина уводит звено цепи далеко.
void ConePushOut::solve(ProximalRound& round, Real speedScale, int maxSteps) {
    std::fill(m_system.velocity.begin(), m_system.velocity.end(), ConeSystem::Twist{});
    m_system.setSoftness(kImpactSoftness);

    // Каждой точке задаётся скорость, при которой она за подшаг поднимется на свою глубину сверх допустимой.
    Lanes fastest{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePatch& patch = m_system.patches[i];
        ConePoints& points = m_system.points[i];
        patch.friction = Lanes{}; // насовсем: после выталкивания площадки не решаются
        points.coneFriction = points.cylinderLimit = Lanes{};
        points.startImpulse = points.bias = Lanes3{};
        if (patch.isLine) { // сдвиг поз держат только запертые направления
            points.lowest = pick(patch.isPlaced > Lanes{}, patch.lowest, Lanes{});
            points.highest = pick(patch.isPlaced > Lanes{}, patch.highest, Lanes{});
        }

        const Lanes excess = points.live * larger(-patch.separation - m_depth, Lanes{});
        // Один множитель на все точки площадки: наклон тела остаётся прежним.
        const Real largestExcess = largest(excess);
        const Real limit = largestExcess > m_maxShift ? m_maxShift / largestExcess : Real(1);
        points.bias.x = points.live *
                        (allowedApproachSpeed(patch, points, m_system.substep) - excess * (limit / m_system.substep));
        fastest = larger(fastest, -points.bias.x);
    }

    round.setTolerance(largest(fastest), speedScale, false);
    round.saveStartVelocities();
    round.restart();
    const int stepLimit = round.newtonSteps + maxSteps;
    if (!round.solvePrimalDual(maxSteps, false)) round.solveByLineSearch(stepLimit - round.newtonSteps);

    m_system.isFactorValid = m_system.isFactorForHolding = false;
    m_system.velocity.back() = {};
}

} // namespace kp
