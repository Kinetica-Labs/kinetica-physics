#include "ConeParting.h"
#include "ConeMath.h"

#include <algorithm>

namespace kp {

// Наименьший сдвиг тел, при котором глубокие точки доходят до поверхности, а прочие не входят глубже. Трения здесь нет: сдвиг исправляет позы, а не
// движение, и трение на стенках клина не дало бы ему разойтись. Раздвигать точки по одной нельзя: сдвинутое тело входит в соседние, и
// куча качается без конца. Держать прочие точки на месте — тоже: у цепи глубина 0,07 мм уводила звено на 7 мм.
void ConeParting::solve(ConeRound& round, Real scale, int most) {
    std::fill(m_system.velocity.begin(), m_system.velocity.end(), ConeSystem::Twist{});
    m_system.soften(kSoft);
    Lanes worst{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePatch& p = m_system.patches[i];
        ConePoints& c = m_system.points[i];
        p.friction = Lanes{}, c.lift = c.limit = Lanes{}, c.start = c.aim = Lanes3{};
        const Lanes excess = c.live * larger(-p.gap - m_rule.depth, Lanes{});
        const Real deepest = largest(excess), limit = deepest > m_rule.most ? m_rule.most / deepest : Real(1); // один на всех: наклон тела прежний
        c.aim.x = c.live * (room(p, c, m_system.substep) - excess * (limit / m_system.substep));
        worst = larger(worst, -c.aim.x);
    }
    round.require(largest(worst), scale, false), round.begin(), round.restart();
    const int last = round.steps + most;
    if (!round.leap(most, false)) round.descend(last - round.steps);
    m_system.kept = m_system.fits = false, m_system.velocity.back() = {};
}

} // namespace kp
