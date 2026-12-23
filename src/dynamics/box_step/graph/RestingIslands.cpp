#include "../body/BodyState.h"
#include "Islands.h"
#include <dynamics/box_step/RestingIslands.h>
#include <dynamics/box_step/ShapePairs.h>

#include <algorithm>
#include <utility>

namespace kp {
namespace {

bool same(Vector3 a, Vector3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

// Скорость самой быстрой точки тела, м/с, — и по скорости в конце кадра, и по пути за него: выталкивание из глубины скорости не даёт.
Real paceOf(const Body& body, const boxstep::BodyState& state, Real dt)
{
    const Real radius = body.boundingRadius();
    const auto farthest = [&](boxstep::F3 shift, boxstep::F3 turn) { return real(shift).length() + radius * real(turn).length(); };
    return std::max(farthest(state.v, state.w), farthest(state.deltaPosition, 2.0f * state.deltaRotation.v) / dt);
}

} // namespace

bool RestingIslands::Mass::operator==(const Mass& other) const { return same(inverseInertia, other.inverseInertia) && inverse == other.inverse; }

int RestingIslands::asleep() const { return int(std::count(m_asleep.begin(), m_asleep.end(), 1)); }

void RestingIslands::wakeAll()
{
    for (size_t i = 0; i < m_asleep.size(); ++i) wake(i);
}

// Кто проснулся: тронут или стоял не так; у тела без массы — тронут. Сочленение держит на ногах оба тела, пока они не спят, а опора его стоит.
StepArray<char> RestingIslands::disturbed(const Around& frame, size_t knownJoints) const
{
    const auto& bodies = frame.bodies;
    StepArray<char> awake(bodies.size());
    for (size_t i = 0; i < bodies.size(); ++i)
        awake[i] = !frame.geometry.untouched(int(i)) || (!m_rests[i] && !bodies[i].isStatic()) || (m_rests[i] && !(Mass::of(bodies[i]) == m_mass[i]));
    const auto stands = [&](int body) { return bodies[size_t(body)].isStatic() ? !awake[size_t(body)] : asleep(size_t(body)); };
    for (size_t j = 0; j < frame.joints.size(); ++j) {
        const Joint& joint = frame.joints[j];
        if (j < knownJoints && !joint.pushes() && stands(joint.a) && stands(joint.b)) continue;
        for (const int body : {joint.a, joint.b}) awake[size_t(body)] |= !bodies[size_t(body)].isStatic();
    }
    return awake;
}

void RestingIslands::begin(const Around& frame, const boxstep::EdgeArray& before, Vector3 gravity, Real h)
{
    const size_t count = frame.bodies.size();
    const size_t knownJoints = std::exchange(m_joints, frame.joints.size());
    if (!same(gravity, m_gravity)) wakeAll(), m_rests.clear();
    if (h != m_h) m_rests = m_asleep; // импульсы касаний — за прежний подшаг: точно стоявшим они уже не ответ
    m_gravity = gravity, m_h = h;
    m_rests.resize(count), m_asleep.resize(count), m_quiet.resize(count), m_mass.resize(count);
    m_any = std::find(m_rests.begin(), m_rests.end(), 1) != m_rests.end();
    if (!m_any) return;

    // Проснувшееся тело будит свой остров и всех, кого касалось: касания могло уже не стать. Новое касание будит оба тела.
    const StepArray<char> awake = disturbed(frame, knownJoints);
    const auto& islands = frame.islands;
    StepArray<char> stirred(count, 0); // по островам
    const auto stir = [&](const boxstep::ContactEdge& edge) { stirred[size_t(islands.of(edge.a))] = stirred[size_t(islands.of(edge.b))] = 1; };
    for (size_t i = 0; i < count; ++i)
        if (awake[i]) stirred[size_t(islands.of(int(i)))] = 1;
    for (const boxstep::ContactEdge& edge : before)
        if (awake[size_t(edge.a)] || awake[size_t(edge.b)]) stir(edge);
    for (const boxstep::ContactEdge& edge : frame.edges)
        if (!edge.kept) stir(edge);

    m_any = false;
    for (size_t i = 0; i < count; ++i) {
        if (stirred[size_t(islands.of(int(i)))]) wake(i), m_rests[i] = 0;
        m_any |= m_rests[i] != 0;
    }
    for (boxstep::ContactEdge& edge : frame.edges)
        if (rests(edge.a) || rests(edge.b)) edge.dynamicA = edge.dynamicB = false;
}

void RestingIslands::lull(const Around& frame, StepArray<boxstep::BodyState>& states, const SleepRule& rule, Real dt)
{
    const auto& bodies = frame.bodies;
    if (rule.time == SleepRule{}.time) return wakeAll();
    bool drowsy = false;
    for (size_t i = 0; i < bodies.size(); ++i) {
        const Body& body = bodies[i];
        if (body.isStatic() || m_asleep[i]) continue;
        const bool quiet = body.shape && !isForced(body) && paceOf(body, states[i], dt) < rule.speed;
        m_quiet[i] = quiet ? m_quiet[i] + dt : Real(0), drowsy |= m_quiet[i] >= rule.time;
    }
    if (!drowsy) return;
    StepArray<char> restless(bodies.size(), 0); // по островам
    const auto keep = [&](int body) { restless[size_t(frame.islands.of(body))] = 1; };
    const auto carried = [&](int a, int b) { return isDriven(bodies[size_t(a)]) || isDriven(bodies[size_t(b)]); };
    for (size_t i = 0; i < bodies.size(); ++i)
        if (!bodies[i].isStatic() && m_quiet[i] < rule.time) keep(int(i));
    for (const boxstep::ContactEdge& edge : frame.edges)
        if (carried(edge.a, edge.b)) keep(edge.a), keep(edge.b);
    for (const Joint& joint : frame.joints)
        if (joint.pushes() || carried(joint.a, joint.b)) keep(joint.a), keep(joint.b);
    for (size_t i = 0; i < bodies.size(); ++i) {
        if (bodies[i].isStatic() || m_asleep[i] || restless[size_t(frame.islands.of(int(i)))]) continue;
        settle(int(i), bodies[i]), m_asleep[i] = 1;
        states[i] = {}, states[i].deltaRotation.w = 1, frame.geometry.halt(int(i));
    }
}

} // namespace kp
