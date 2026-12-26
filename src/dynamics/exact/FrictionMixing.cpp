#include "FrictionMixing.hpp"

namespace kp {
namespace {

constexpr Real kLost = 10; // во сколько раз поправка больше наименьшей, когда прежние круги уже ни о чём не говорят

} // namespace

StepArray<Real> FrictionMixing::impulses() const {
    StepArray<Real> all;
    for (size_t p : m_sliding)
        for (Real x : m_state.pairs[p].impulse) all.push_back(x);
    return all;
}

void FrictionMixing::set(Pair& pair, const Slip& impulse) {
    m_friction.applyFriction(
        pair, {impulse[0] - pair.impulse[0], impulse[1] - pair.impulse[1], impulse[2] - pair.impulse[2]}, true, true);
    pair.impulse = impulse;
}

void FrictionMixing::start() {
    StepArray<size_t> sliding;
    for (size_t p : m_system.pairs)
        if (!m_state.stuck[p]) sliding.push_back(p);
    if (sliding != m_sliding) {
        m_sliding = sliding;
        forget();
    }
    m_before = impulses();
}

void FrictionMixing::forget() {
    StepArray<Real> weight;
    for (size_t p : m_sliding) {
        const Pair& pair = m_state.pairs[p];
        weight.insert(weight.end(), {pair.response[0], pair.response[1], pair.response[2] * pair.reach});
    }
    m_mixing = AndersonMixing(std::move(weight));
}

void FrictionMixing::mix(Real worst) {
    if (worst < m_least) {
        m_least = worst;
        m_best.clear();
        for (size_t p : m_system.pairs) m_best.push_back(m_state.pairs[p].impulse);
    }
    if (worst > kLost * m_least) forget();
    const StepArray<Real> next = m_mixing.next(m_before, impulses());
    for (size_t i = 0; i < m_sliding.size(); ++i)
        set(m_state.pairs[m_sliding[i]], {next[3 * i], next[3 * i + 1], next[3 * i + 2]});
}

void FrictionMixing::restoreBest() {
    for (size_t q = 0; q < m_best.size(); ++q)
        if (!m_state.stuck[m_system.pairs[q]]) set(m_state.pairs[m_system.pairs[q]], m_best[q]);
}

} // namespace kp
