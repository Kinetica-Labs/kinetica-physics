#include <math/StepMemory.h>
#include "CoupledSolve.h"

#include "ActiveSet.h"

#include <algorithm>
#include <array>
#include <limits>

namespace kp {
namespace {

constexpr Real kLimitRoundoff = Real(1e-12); // доля предела: превышение меньше — округление
constexpr int kMaxDriveFlips = 4; // сколько раз привод может упереться в предел силы и отпуститься

// Доля предела, которую занимает импульс.
Real shareOf(Real impulse, Real limit) {
    return impulse <= 0 ? Real(0) : limit > 0 ? impulse / limit : std::numeric_limits<Real>::infinity();
}

} // namespace

// Накопленные импульсы и цели скорости по всем линиям системы: нормали, трение пар, связи. Пара,
// которая не скользит, за отрезок не должна сдвинуться. Без сил её точка касания сама ушла бы с
// ускорением drift, поэтому трение обязано оставить ей встречную скорость.
void CoupledSolve::startTogether(const System& s, const StepArray<Real>& goal, StepArray<Real>& current,
                                 StepArray<Real>& target) const {
    const size_t n = s.rows.size();
    const size_t firstBond = n + 3 * s.pairs.size();
    for (size_t i = 0; i < n; ++i) {
        current[i] = m_state.sum[s.rows[i]];
        target[i] = goal[s.rows[i]];
    }
    for (size_t p = 0; p < s.pairs.size(); ++p) {
        for (size_t k = 0; k < 3; ++k) {
            current[n + 3 * p + k] = m_state.pairs[s.pairs[p]].impulse[k];
            target[n + 3 * p + k] = -m_state.holdTime * m_state.pairs[s.pairs[p]].drift[k];
        }
    }
    for (size_t j = 0; j < m_state.bonds.size(); ++j) {
        current[firstBond + j] = m_state.bondImpulse[j];
        target[firstBond + j] = m_state.bondGoal[j];
    }
}

// Неизвестные: все нормали, линии трения несорвавшихся пар и связи без упора. Вращение вокруг
// нормали — только если у пары больше одной точки касания.
StepArray<char> CoupledSolve::unknownsOf(const System& s) const {
    const size_t n = s.rows.size();
    const size_t firstBond = n + 3 * s.pairs.size();
    StepArray<char> unknown(s.lines.size(), 0);
    for (size_t i = 0; i < n; ++i) unknown[i] = 1;
    for (size_t p = 0; p < s.pairs.size(); ++p)
        for (size_t k = 0; k < 3; ++k)
            unknown[n + 3 * p + k] = m_state.stuck[s.pairs[p]] && (k < 2 || m_state.pairs[s.pairs[p]].reach > 0);
    for (size_t j = 0; j < m_state.bonds.size(); ++j)
        unknown[firstBond + j] = m_state.bondActive[j] && !m_state.saturated[j];
    return unknown;
}

// Запас скорости над целью вдоль линии i при импульсах λ равен free[i] + Σ A[i][j] λ[j]; free —
// запас, какой был бы без неизвестных импульсов вовсе. Слагаемое, удерживающее импульсы вблизи
// centre: к диагонали добавляется ε Aᵢᵢ, к свободному члену — −ε Aᵢᵢ centreᵢ.
StepArray<Real> CoupledSolve::freeTerms(const System& s, const StepArray<char>& unknown, const StepArray<Real>& current,
                                        const StepArray<Real>& target, const StepArray<Real>& centre) const {
    StepArray<Real> free(s.lines.size(), 0);
    for (size_t i = 0; i < s.lines.size(); ++i) {
        if (!unknown[i]) continue;
        free[i] = m_state.speed(s.lines[i]) - target[i] - kProximal * s.diagonal[i] * centre[i];
        for (const Entry& entry : s.matrix[i])
            if (unknown[entry.column]) free[i] -= entry.value * current[entry.column];
    }
    return free;
}

// Предел Кулона для несорвавшихся пар: сила — μ Σ λn, момент — μ Σ λn rᵢ, вместе — эллипсоид
// (PairFriction::withinLimit). Пара, вышедшая за предел, срывается; true — сорвалась хоть одна.
bool CoupledSolve::releaseSlipping(const System& s, const StepArray<Real>& force) {
    const size_t n = s.rows.size();
    bool released = false;
    for (size_t p = 0; p < s.pairs.size(); ++p) {
        const Pair& pair = m_state.pairs[s.pairs[p]];
        if (!m_state.stuck[s.pairs[p]]) continue;
        Real load = 0, leverLoad = 0;
        for (size_t row = pair.first; row < pair.last; ++row) {
            if (s.rowPlace[row] == n) continue;
            load += std::max(Real(0), force[s.rowPlace[row]]);
            leverLoad += std::max(Real(0), force[s.rowPlace[row]]) * (m_state.rows[row].point - pair.centre).length();
        }
        const Real* x = &force[n + 3 * p];
        const Real slide = shareOf(sqrt(x[0] * x[0] + x[1] * x[1]), pair.friction * load);
        const Real twist = shareOf(abs(x[2]), pair.friction * leverLoad);
        if ((1 + slide * slide) * (1 + twist * twist) > 2 + kLimitRoundoff) {
            m_state.stuck[s.pairs[p]] = 0;
            released = true;
        }
    }
    return released;
}

// Предел силы привода. Привод, которому для заданной скорости нужен импульс больше предельного,
// прикладывает предельный и из неизвестных выходит. Упёршийся привод возвращается, если скорость
// перешла заданную: значит, полная сила уже не нужна. true — набор неизвестных изменился.
bool CoupledSolve::releaseDrives(const System& s, const StepArray<char>& unknown, StepArray<Real>& current,
                                 const StepArray<Real>& target, const StepArray<Real>& force) {
    const size_t firstBond = s.rows.size() + 3 * s.pairs.size();
    bool released = false;
    for (size_t j = 0; j < m_state.bonds.size(); ++j) {
        const Real cap = m_state.driveCap(j);
        const size_t i = firstBond + j;
        if (!m_state.bondActive[j] || cap == std::numeric_limits<Real>::infinity()) continue;
        if (!m_state.saturated[j]) {
            if (abs(force[i]) <= cap * (1 + kLimitRoundoff)) continue;
            m_state.saturated[j] = force[i] > 0 ? 1 : -1;
            m_state.applyLine(s.lines[i], m_state.saturated[j] * cap - m_state.bondImpulse[j]);
            current[i] = m_state.bondImpulse[j] = m_state.saturated[j] * cap;
            released = true;
            continue;
        }
        Real excess = m_state.speed(s.lines[i]) - target[i];
        for (const Entry& entry : s.matrix[i])
            if (unknown[entry.column]) excess += entry.value * (force[entry.column] - current[entry.column]);
        if (m_state.saturated[j] * excess > kSolved && m_state.bondFlips[j]++ < kMaxDriveFlips) {
            m_state.saturated[j] = 0;
            released = true;
        }
    }
    return released;
}

// Найденные импульсы прикладываются к телам; возвращает наибольшую поправку скорости.
Real CoupledSolve::applyTogether(const System& s, const StepArray<Real>& force) {
    const size_t n = s.rows.size();
    const size_t firstBond = n + 3 * s.pairs.size();
    Real worst = 0;
    for (size_t i = 0; i < n; ++i) {
        const Row& row = m_state.rows[s.rows[i]];
        const Real normal = std::max(Real(0), force[i]);
        m_state.apply(row, (normal - m_state.sum[s.rows[i]]) * row.normal);
        worst = std::max(worst, abs(normal - m_state.sum[s.rows[i]]) / row.normalMass);
        m_state.sum[s.rows[i]] = normal;
    }
    for (size_t p = 0; p < s.pairs.size(); ++p) {
        Pair& pair = m_state.pairs[s.pairs[p]];
        if (!m_state.stuck[s.pairs[p]]) continue;
        const Slip x = {force[n + 3 * p], force[n + 3 * p + 1], pair.reach > 0 ? force[n + 3 * p + 2] : Real(0)};
        const Slip change = {x[0] - pair.impulse[0], x[1] - pair.impulse[1], x[2] - pair.impulse[2]};
        m_friction.applyFriction(pair, change, true, true);
        pair.impulse = x;
        worst = std::max({worst, abs(change[0]) * pair.response[0], abs(change[1]) * pair.response[1],
                          abs(change[2]) * pair.response[2] * pair.reach});
    }
    for (size_t j = 0; j < m_state.bonds.size(); ++j) {
        if (!m_state.bondActive[j] || m_state.saturated[j]) continue;
        const Real impulse = m_state.bonds[j].oneSided ? std::max(Real(0), force[firstBond + j]) : force[firstBond + j];
        const Real change = impulse - m_state.bondImpulse[j];
        m_state.applyLine(s.lines[firstBond + j], change);
        m_state.bondImpulse[j] = impulse;
        worst = std::max(worst, abs(change) * s.diagonal[firstBond + j]);
    }
    return worst;
}

// Точное решение сил опоры вместе с трением покоя. Неизвестные — нормальные импульсы и импульсы
// трения тех пар, которые не скользят: у них скольжение обязано остаться нулевым, это линейные
// равенства, и они решаются одной системой с нормалями. Пара, у которой нужное трение вышло за
// предел Кулона, срывается: её трение дальше считается отдельно (solveFriction). Перебор повторяется,
// пока срываются пары или упираются приводы. Возвращает наибольшую поправку скорости.
Real CoupledSolve::solveTogether(const System& s, const StepArray<Real>& goal, StepArray<Real>& centre) {
    const size_t total = s.lines.size();
    StepArray<Real> current(total);
    StepArray<Real> target(total, 0);
    StepArray<Real> force(total);
    startTogether(s, goal, current, target);
    if (centre.empty()) centre = current;
    for (bool released = true; released;) {
        const StepArray<char> unknown = unknownsOf(s);
        ActiveSet(m_state.bodies, s, m_state.bonds, m_state.pressing, m_state.bondPressing)
            .solve(unknown, freeTerms(s, unknown, current, target, centre), force);
        released = releaseSlipping(s, force);
        if (releaseDrives(s, unknown, current, target, force)) released = true;
    }
    return applyTogether(s, force);
}

// Невязка точной части задачи при нынешних импульсах, в единицах скорости: насколько скорость
// давящей точки отличается от цели, а недавящей — меньше её; насколько скользит пара, которую
// держит трение покоя; насколько не выполнены связи сочленений.
Real CoupledSolve::residual(const System& s, const StepArray<Real>& goal) const {
    Real worst = 0;
    for (size_t i : s.rows) {
        const Real excess = m_state.relativeSpeed(m_state.rows[i], m_state.rows[i].normal) - goal[i];
        worst = std::max(worst, m_state.sum[i] > 0 ? abs(excess) : -excess);
    }
    for (size_t q : s.pairs) {
        if (!m_state.stuck[q]) continue;
        const Slip now = m_friction.slip(m_state.pairs[q]);
        for (size_t k = 0; k < 3; ++k)
            worst = std::max(worst, abs(now[k] + m_state.holdTime * m_state.pairs[q].drift[k]) *
                                        (k == 2 ? m_state.pairs[q].reach : Real(1)));
    }
    const size_t firstBond = s.lines.size() - m_state.bonds.size();
    for (size_t j = 0; j < m_state.bonds.size(); ++j) {
        if (!m_state.bondActive[j] || m_state.saturated[j]) continue;
        // У податливой линии цель — для скорости вместе с её собственной подачей.
        const Real excess = m_state.speed(s.lines[firstBond + j]) + s.soft[firstBond + j] * m_state.bondImpulse[j] -
                            m_state.bondGoal[j];
        worst = std::max(worst, m_state.bonds[j].oneSided && m_state.bondImpulse[j] <= 0 ? -excess : abs(excess));
    }
    return worst;
}

} // namespace kp
