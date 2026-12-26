// Покой и сон островов основного шага (RestingIslands.hpp): findResting начинает кадр, putToSleep кончает.

#include "RestingIslands.hpp"
#include "Islands.hpp"
#include "body/BodyState.hpp"
#include "collision/ContactSearch.hpp"

#include <algorithm>
#include <utility>

namespace kp {
namespace {

bool areEqual(Vector3 a, Vector3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

// Скорость самой быстрой точки тела, м/с: |v| + R |ω|. Берётся большая из скорости в конце кадра и сдвига за
// кадр, делённого на dt: выталкивание из пересечения сдвигает тело, а скорости не даёт.
Real fastestPointSpeed(const Body& body, const BodyState& state, Real dt) {
    const Real radius = body.boundingRadius();
    const auto speedOf = [&](Float3 linear, Float3 angular) {
        return toReal(linear).length() + radius * toReal(angular).length();
    };
    const Float3 turnAngle = 2.0f * state.deltaRotation.vectorPart; // угол малого поворота, рад
    return std::max(speedOf(state.linearVelocity, state.angularVelocity), speedOf(state.deltaPosition, turnAngle) / dt);
}

} // namespace

bool RestingIslands::Mass::operator==(const Mass& other) const {
    return areEqual(inverseInertia, other.inverseInertia) && inverseMass == other.inverseMass;
}

int RestingIslands::asleepCount() const { return int(std::count(m_asleep.begin(), m_asleep.end(), 1)); }

void RestingIslands::wakeAll() {
    for (size_t i = 0; i < m_asleep.size(); ++i) wake(i);
}

// Кого кадр потревожил: тело сдвинулось, не стояло или сменило массу. Сочленение, кроме того, будит свои тела,
// если оно новое, само двигает тела или одно из них не стоит; стоят только спящие тела и нетронутая опора.
StepArray<char> RestingIslands::disturbedBodies(const FrameContext& frame, size_t knownJoints) const {
    const auto& bodies = frame.bodies;
    StepArray<char> awake(bodies.size());
    for (size_t i = 0; i < bodies.size(); ++i) {
        const bool moved = !frame.contactSearch.isStationary(int(i));
        const bool wasAwake = !m_resting[i] && !bodies[i].hasInfiniteMass();
        const bool massChanged = m_resting[i] && !(Mass::of(bodies[i]) == m_mass[i]);
        awake[i] = moved || wasAwake || massChanged;
    }

    const auto stands = [&](int body) { return bodies[body].hasInfiniteMass() ? !awake[body] : asleep(size_t(body)); };
    for (size_t j = 0; j < frame.joints.size(); ++j) {
        const Joint& joint = frame.joints[j];
        if (j < knownJoints && !joint.pushes() && stands(joint.a) && stands(joint.b)) continue;
        for (const int body : {joint.a, joint.b}) awake[body] |= !bodies[body].hasInfiniteMass();
    }
    return awake;
}

// Острова, которые надо разбудить. Потревоженное тело будит свой остров и острова всех, кого касалось в прошлом
// кадре: того касания могло уже не стать. Новое касание будит оба острова.
StepArray<char> RestingIslands::disturbedIslands(const FrameContext& frame, const EdgeArray& previous,
                                                 size_t knownJoints) const {
    const size_t count = frame.bodies.size();
    const StepArray<char> awake = disturbedBodies(frame, knownJoints);
    const auto& islands = frame.islands;
    StepArray<char> disturbed(count, 0); // по островам
    const auto markBoth = [&](const ContactEdge& edge) {
        disturbed[islands.of(edge.a)] = disturbed[islands.of(edge.b)] = 1;
    };
    for (size_t i = 0; i < count; ++i)
        if (awake[i]) disturbed[islands.of(int(i))] = 1;
    for (const ContactEdge& edge : previous)
        if (awake[edge.a] || awake[edge.b]) markBoth(edge);
    for (const ContactEdge& edge : frame.edges)
        if (!edge.isUnchanged) markBoth(edge);
    return disturbed;
}

// Покой при другой тяжести не годится совсем. При другом подшаге стоящими остаются только спящие: импульсы касаний
// остальных посчитаны за прежний подшаг.
void RestingIslands::forgetOutdated(Vector3 gravity, Real h) {
    if (!areEqual(gravity, m_gravity)) {
        wakeAll();
        m_resting.clear();
    }
    if (h != m_substep) m_resting = m_asleep;
    m_gravity = gravity;
    m_substep = h;
}

void RestingIslands::findResting(const FrameContext& frame, const EdgeArray& previous, Vector3 gravity, Real h) {
    const size_t count = frame.bodies.size();
    const size_t knownJoints = std::exchange(m_jointCount, frame.joints.size());
    forgetOutdated(gravity, h);
    m_resting.resize(count);
    m_asleep.resize(count);
    m_quietTime.resize(count);
    m_mass.resize(count);
    m_hasResting = std::find(m_resting.begin(), m_resting.end(), 1) != m_resting.end();
    if (!m_hasResting) return;

    const StepArray<char> disturbed = disturbedIslands(frame, previous, knownJoints);
    m_hasResting = false;
    for (size_t i = 0; i < count; ++i) {
        if (disturbed[frame.islands.of(int(i))]) {
            wake(i);
            m_resting[i] = 0;
        }
        m_hasResting |= m_resting[i] != 0;
    }
    for (ContactEdge& edge : frame.edges)
        if (isResting(edge.a) || isResting(edge.b)) edge.isActiveA = edge.isActiveB = false;
}

// Острова, которым спать нельзя: в них есть тело, которое ещё не затихло, касание или сочленение с телом,
// движимым извне, или сочленение, которое само двигает тела (привод, натянутая привязь).
StepArray<char> RestingIslands::restlessIslands(const FrameContext& frame, const SleepRule& rule) const {
    const auto& bodies = frame.bodies;
    StepArray<char> restless(bodies.size(), 0); // по островам
    const auto keepAwake = [&](int body) { restless[frame.islands.of(body)] = 1; };
    const auto isDrivenPair = [&](int a, int b) { return isDriven(bodies[a]) || isDriven(bodies[b]); };
    for (size_t i = 0; i < bodies.size(); ++i)
        if (!bodies[i].hasInfiniteMass() && m_quietTime[i] < rule.time) keepAwake(int(i));
    for (const ContactEdge& edge : frame.edges)
        if (isDrivenPair(edge.a, edge.b)) {
            keepAwake(edge.a);
            keepAwake(edge.b);
        }
    for (const Joint& joint : frame.joints)
        if (joint.pushes() || isDrivenPair(joint.a, joint.b)) {
            keepAwake(joint.a);
            keepAwake(joint.b);
        }
    return restless;
}

void RestingIslands::putToSleep(const FrameContext& frame, StepArray<BodyState>& states, const SleepRule& rule,
                                Real dt) {
    const auto& bodies = frame.bodies;
    if (rule.time == SleepRule{}.time) return wakeAll(); // время по умолчанию — бесконечность: сна нет

    // Тело, которое тихо дольше rule.time, делает остров кандидатом на сон.
    bool anyQuietLongEnough = false;
    for (size_t i = 0; i < bodies.size(); ++i) {
        const Body& body = bodies[i];
        if (body.hasInfiniteMass() || m_asleep[i]) continue;
        const bool quiet = body.shape && !isForced(body) && fastestPointSpeed(body, states[i], dt) < rule.speed;
        m_quietTime[i] = quiet ? m_quietTime[i] + dt : Real(0);
        anyQuietLongEnough |= m_quietTime[i] >= rule.time;
    }
    if (!anyQuietLongEnough) return;

    const StepArray<char> restless = restlessIslands(frame, rule);
    for (size_t i = 0; i < bodies.size(); ++i) {
        if (bodies[i].hasInfiniteMass() || m_asleep[i] || restless[frame.islands.of(int(i))]) continue;
        markResting(int(i), bodies[i]);
        m_asleep[i] = 1;
        states[i] = {};
        states[i].deltaRotation.scalarPart = 1;
        frame.contactSearch.halt(int(i));
    }
}

} // namespace kp
