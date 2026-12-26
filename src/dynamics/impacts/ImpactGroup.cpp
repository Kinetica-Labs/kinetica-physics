// Точки решаются по очереди, каждая точно, пока ответ меняется (Гаусс — Зейдель). Через стопку удар так идёт медленно:
// у тяжёлого мяча на десяти лёгких ящиках обходов нужны тысячи. Поэтому следующий обход начинается не с последнего
// ответа, а со смеси трёх последних, и хватает десятков.

#include "ImpactGroup.hpp"

#include <algorithm>

namespace kp {
namespace {

// Доля энергии удара, до которой он решается: 1e-8 — это десятитысячная доля скорости. Грубее нельзя: куб, упавший
// плашмя, отскакивал бы чуть закрученным, потому что его углы решаются по очереди.
constexpr Real kSettled = Real(1e-8);

// Поправки соседних обходов бывают почти параллельны, и тогда веса смеси неопределённы. Прибавка этой доли к энергии
// каждой поправки выбирает из них наименьшие.
constexpr Real kDistinct = Real(1e-8);

} // namespace

void ImpactGroup::addBody(const ImpactBody& body) {
    m_before.push_back(body);
    m_after.push_back(body);
}

void ImpactGroup::addPoint(const ImpactPoint& point) {
    m_points.push_back(StruckPoint(point, m_before, m_bounceSpeed));
    m_start.push_back({});
    m_known = 0; // прежние обходы этой точки не видели
}

void ImpactGroup::beginRound() {
    if (m_known == kMemory) mixRounds();
    for (size_t i = 0; i < m_points.size(); ++i) m_start[i] = m_points[i].impulse();
}

// Поправки обходов убывают почти как геометрическая прогрессия, поэтому остаток виден по двум последним.
bool ImpactGroup::endRound() {
    const Real energy = remember();
    const bool isShrinking = energy < m_lastEnergy;
    const Real rate = isShrinking ? energy / m_lastEnergy : Real(0);
    m_known = isShrinking ? std::min(m_known + 1, kMemory) : 1; // поправка выросла: прежние обходы уже не советчики
    m_lastEnergy = energy;
    m_largestEnergy = std::max(m_largestEnergy, energy);
    return energy <= kSettled * (1 - rate) * (1 - rate) * m_largestEnergy;
}

// Записывает обход на место самого старого и возвращает энергию его поправки, Дж.
Real ImpactGroup::remember() {
    m_last = (m_last + 1) % kMemory;
    Round& round = m_rounds[m_last];
    round.impulses.clear();
    round.corrections.clear();
    round.motions.clear();
    for (size_t i = 0; i < m_points.size(); ++i) {
        round.impulses.push_back(m_points[i].impulse());
        round.corrections.push_back(m_points[i].impulse() - m_start[i]);
    }
    for (const ImpactBody& body : m_after) round.motions.push_back({body.velocity, body.spin});

    for (size_t i = 0; i < kMemory; ++i) {
        const auto& other = m_rounds[i].corrections;
        Real product = 0;
        for (size_t k = 0; k < std::min(other.size(), m_points.size()); ++k)
            product += m_points[k].softness().dot(round.corrections[k].scaled(other[k]));
        m_products[i][m_last] = m_products[m_last][i] = product;
    }
    const Real energy = m_products[m_last][m_last];
    m_products[m_last][m_last] = (1 + kDistinct) * energy;
    return energy;
}

// Ускорение Андерсона (J. ACM 12, 1965): из всех смесей трёх последних ответов та, при которой та же смесь их поправок
// наименьшая. Веса w в сумме — единица, а их отношения те же, что у решения G w = 1, где G — скалярные произведения
// поправок. По правилу Крамера это сумма векторных произведений строк G; делить на определитель не нужно.
void ImpactGroup::mixRounds() {
    const auto row = [&](size_t i) { return Vector3{m_products[i][0], m_products[i][1], m_products[i][2]}; };
    const Vector3 ratios = row(1).cross(row(2)) + row(2).cross(row(0)) + row(0).cross(row(1));
    const Real sum = ratios.x + ratios.y + ratios.z;
    if (!(sum > 0)) return; // поправки одинаковы: ни одна смесь не лучше другой
    const Vector3 weights = (1 / sum) * ratios;
    const auto mix = [&](auto part) {
        return weights.x * part(m_rounds[0]) + weights.y * part(m_rounds[1]) + weights.z * part(m_rounds[2]);
    };
    for (size_t i = 0; i < m_points.size(); ++i)
        m_points[i].setImpulse(mix([i](const Round& round) { return round.impulses[i]; }));
    for (size_t i = 0; i < m_after.size(); ++i) {
        m_after[i].velocity = mix([i](const Round& round) { return round.motions[i].velocity; });
        m_after[i].spin = mix([i](const Round& round) { return round.motions[i].spin; });
    }
}

// Отскок по Ньютону вместе с трением может прибавить энергии (парадокс Кейна, 1984). Импульсы, взятые в доле s,
// меняют энергию тел на linear · s + square · s²: при малых s она убывает, и s берётся там, где прибавка становится
// нулём. Сошлись обходы или нет, для этого неважно.
void ImpactGroup::limitEnergy() {
    Real linear = 0, square = 0;
    for (const StruckPoint& point : m_points) {
        const StruckPoint::Work work = point.work(m_before, m_after);
        linear += work.linear;
        square += work.square;
    }
    if (linear + square <= 0) return;
    const Real share = std::max(Real(0), -linear / square);
    for (size_t i = 0; i < m_after.size(); ++i) {
        m_after[i].velocity = m_before[i].velocity + share * (m_after[i].velocity - m_before[i].velocity);
        m_after[i].spin = m_before[i].spin + share * (m_after[i].spin - m_before[i].spin);
    }
}

} // namespace kp
