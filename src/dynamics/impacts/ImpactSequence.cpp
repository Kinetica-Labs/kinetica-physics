#include "ImpactSequence.hpp"

#include "ImpactSpread.hpp"

#include <algorithm>

namespace kp {

ImpactSequence::ImpactSequence(const FlyingPairs::Frame& frame)
    : m_bounceSpeed(frame.step.bounceSpeed),
      m_pairs(frame),
      m_strikes(frame.states.size(), 0),
      m_lastStamp(m_pairs.size(), -1) {
    size_t elasticPairs = 0;
    for (size_t i = 0; i < m_pairs.size(); ++i) {
        elasticPairs += m_pairs[i].isElastic;
        predict(int(i), 0);
    }
    if (m_meetings.empty()) return;

    m_pairs.linkToBodies();
    const size_t mostStrikes = size_t(frame.step.impactSweeps) * elasticPairs;
    for (size_t strikes = 0; strikes < mostStrikes && !m_meetings.empty();) {
        const Meeting meeting = takeEarliest();
        if (meeting.stamp != stampOf(m_pairs[size_t(meeting.pair)])) continue;
        strike(meeting.pair, meeting.time);
        ++strikes;
    }
}

// Ставит в очередь первую встречу упругой пары не раньше now, если она случится в этом кадре.
void ImpactSequence::predict(int index, Real now) {
    const BodyPair& pair = m_pairs[size_t(index)];
    const int stamp = stampOf(pair);
    if (!pair.isElastic || m_lastStamp[size_t(index)] == stamp) return;
    m_lastStamp[size_t(index)] = stamp;
    const Real time = m_pairs.meetingTime(pair, now);
    if (time == FlyingPairs::kNever) return;
    m_meetings.push_back({time, index, stamp});
    std::push_heap(m_meetings.begin(), m_meetings.end());
}

ImpactSequence::Meeting ImpactSequence::takeEarliest() {
    std::pop_heap(m_meetings.begin(), m_meetings.end());
    const Meeting meeting = m_meetings.back();
    m_meetings.pop_back();
    return meeting;
}

void ImpactSequence::strike(int pair, Real time) {
    const ImpactSpread impact(m_pairs, pair, time, m_bounceSpeed);
    for (size_t i = 0; i < impact.size(); ++i) {
        if (!impact.isStruck(i)) continue;
        m_pairs.flight(impact.body(i)).resumeAt(time, impact.after(i).velocity, impact.after(i).spin);
        ++m_strikes[size_t(impact.body(i))];
    }
    for (size_t i = 0; i < impact.size(); ++i) {
        if (!impact.isStruck(i)) continue;
        for (const int each : m_pairs.pairsOf(impact.body(i))) predict(each, time);
    }
}

} // namespace kp
