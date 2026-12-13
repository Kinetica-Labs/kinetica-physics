#include "CubeBodies.h"

#include "FloatData.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace kp::gpu {
namespace {

Vector3 vectorOf(const float v[3]) { return {v[0], v[1], v[2]}; }
Quaternion turnOf(const float q[4]) { return {q[0], q[1], q[2], q[3]}; }
void store(float to[3], Vector3 v) { to[0] = float(v.x), to[1] = float(v.y), to[2] = float(v.z); }

// Вектор поворота от from к to, рад: ось на угол, кратчайшим путём.
Vector3 turnBetween(Quaternion from, Quaternion to) {
    Quaternion d = to * from.conjugate();
    if (d.w < 0) d = {-d.w, -d.x, -d.y, -d.z};
    const Vector3 axis{d.x, d.y, d.z};
    const Real sine = axis.length();
    return sine < Real(1e-12) ? Vector3{} : (2 * kp::atan2(sine, d.w) / sine) * axis;
}

} // namespace

CubeBodies::CubeBodies(const Device& device, Arrays arrays, void* rigid, const std::vector<Body>& bodies, const std::vector<int>& order, int dynamic)
    : m_device(device), m_arrays(arrays), m_rigid(rigid), m_apply(device.function("cubeApplyForces")), m_pin(device.function("cubeForcePin")),
      m_blast(device.function("cubeBlast")), m_order(order), m_dynamic(dynamic) {
    for (const Body& body : bodies) m_inverseMass.push_back(body.mass.inverseMass), m_inverseInertia.push_back(body.mass.inverseInertia);
}

const std::vector<CubeSystem::State>& CubeBodies::states() {
    if (m_fresh) return m_states;
    std::vector<float> position, orientation, state;
    std::vector<int> asleep;
    m_arrays.position.download(position), m_arrays.orientation.download(orientation), m_arrays.state.download(state);
    if (m_arrays.asleep) m_arrays.asleep->download(asleep);
    m_states.resize(m_order.size());
    for (size_t k = 0; k < m_order.size(); ++k) {
        const size_t i = size_t(m_order[k]);
        CubeSystem::State& o = m_states[k];
        std::copy_n(&position[3 * i], 3, o.position), std::copy_n(&orientation[4 * i], 4, o.orientation);
        std::copy_n(&state[kStateFloats * i], 3, o.velocity), std::copy_n(&state[kStateFloats * i + 3], 3, o.spin); // скорость и вращение — начало записи
        o.asleep = i < asleep.size() && asleep[i] != 0;
    }
    m_fresh = true;
    return m_states;
}

// Тело тронуто снаружи: счёт его покоя — меньше нуля, и ближайший шаг будит его остров (SleepKernels.cu). Неподвижное тело
// опора кому угодно: тронуты все.
void CubeBodies::disturb(int body) {
    if (!m_arrays.rest) return;
    const size_t place = size_t(m_order[size_t(body)]);
    const std::vector<float> touched(place < size_t(m_dynamic) ? 1 : size_t(m_dynamic), -1.0f);
    m_arrays.rest->upload(touched.data(), place < size_t(m_dynamic) ? place : 0, touched.size());
}

void CubeBodies::setVelocity(int body, Vector3 velocity, Vector3 spin) {
    CubeSystem::State& s = mirror(body);
    if (m_order[size_t(body)] >= m_dynamic) throw std::runtime_error("CubeBodies: неподвижному телу скорость не задают — объявите его ведомым (CubeSystem: led)");
    store(s.velocity, velocity), store(s.spin, spin);
    const float record[6] = {s.velocity[0], s.velocity[1], s.velocity[2], s.spin[0], s.spin[1], s.spin[2]};
    m_arrays.state.upload(record, size_t(kStateFloats) * size_t(m_order[size_t(body)]), 6);
    if (std::any_of(record, record + 6, [](float v) { return v != 0; })) disturb(body); // остановка стоящего никого не будит
}

void CubeBodies::setPose(int body, Vector3 position, Quaternion orientation) {
    CubeSystem::State& s = mirror(body);
    const Quaternion q = orientation.unit();
    const float turn[4] = {float(q.w), float(q.x), float(q.y), float(q.z)};
    store(s.position, position), std::copy_n(turn, 4, s.orientation);
    const size_t i = size_t(m_order[size_t(body)]);
    m_arrays.position.upload(s.position, 3 * i, 3), m_arrays.orientation.upload(s.orientation, 4 * i, 4), m_moved = true;
    disturb(body);
}

void CubeBodies::leadTo(int body, Vector3 position, Quaternion orientation, Real dt) {
    const CubeSystem::State& s = mirror(body);
    if (m_order[size_t(body)] >= m_dynamic || m_inverseMass[size_t(body)] != 0) throw std::runtime_error("CubeBodies: в позу ведут только ведомое тело (CubeSystem: led)");
    setVelocity(body, (1 / dt) * (position - vectorOf(s.position)), (1 / dt) * turnBetween(turnOf(s.orientation), orientation));
}

CubeBodies::Wrench CubeBodies::wrenchAt(int body, Vector3 linear, Vector3 point) {
    return {linear, (point - vectorOf(mirror(body).position)).cross(linear)};
}

void CubeBodies::applyForce(int body, const Wrench& wrench) {
    if (m_inverseMass.at(size_t(body)) == 0) return;
    if (m_wrench.empty()) m_wrench.assign(6 * size_t(m_dynamic), 0.0f);
    float* sum = &m_wrench[6 * size_t(m_order[size_t(body)])];
    const Real add[6] = {wrench.linear.x, wrench.linear.y, wrench.linear.z, wrench.angular.x, wrench.angular.y, wrench.angular.z};
    for (int k = 0; k < 6; ++k) sum[k] += float(add[k]);
    m_forced = true, disturb(body);
}

void CubeBodies::applyImpulse(int body, const Wrench& wrench) {
    const Real inverseMass = m_inverseMass.at(size_t(body));
    if (inverseMass == 0) return;
    const CubeSystem::State& s = mirror(body);
    const Quaternion q = turnOf(s.orientation);
    const Vector3 turned = q.rotate(m_inverseInertia[size_t(body)].scaled(q.rotateInverse(wrench.angular))); // I⁻¹ L в мировых осях
    setVelocity(body, vectorOf(s.velocity) + inverseMass * wrench.linear, vectorOf(s.spin) + turned);
}

void CubeBodies::blast(Vector3 center, Real radius, Real speed) {
    float at[3], reach = float(radius), push = float(speed);
    store(at, center);
    void* arguments[] = {m_rigid, at, &reach, &push};
    m_device.launch(m_blast, m_dynamic, arguments), m_fresh = false;
}

bool CubeBodies::begin() {
    if (m_forced && !m_onDevice) m_onDevice = std::make_unique<DeviceArray<float>>(m_device, m_wrench.size());
    if (m_forced) m_onDevice->upload(m_wrench);
    return std::exchange(m_moved, false);
}

void CubeBodies::pinIslands(void* parent, void* touched, void* pairsIn, int limit) {
    if (!m_forced) return;
    void* arguments[] = {m_onDevice->argument(), &m_dynamic, parent, touched, pairsIn, &limit};
    m_device.launch(m_pin, m_dynamic, arguments);
}

void CubeBodies::push(float h) {
    if (!m_forced) return;
    void* arguments[] = {m_rigid, m_onDevice->argument(), &h};
    m_device.launch(m_apply, m_dynamic, arguments);
}

void CubeBodies::end() {
    if (m_forced) std::fill(m_wrench.begin(), m_wrench.end(), 0.0f), m_forced = false;
    m_fresh = false;
}

} // namespace kp::gpu
