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
    : device_(device), arrays_(arrays), rigid_(rigid), apply_(device.function("cubeApplyForces")), pin_(device.function("cubeForcePin")),
      blast_(device.function("cubeBlast")), order_(order), dynamic_(dynamic) {
    for (const Body& body : bodies) inverseMass_.push_back(body.mass.inverseMass), inverseInertia_.push_back(body.mass.inverseInertia);
}

const std::vector<CubeSystem::State>& CubeBodies::states() {
    if (fresh_) return states_;
    std::vector<float> position, orientation, state;
    std::vector<int> asleep;
    arrays_.position.download(position), arrays_.orientation.download(orientation), arrays_.state.download(state);
    if (arrays_.asleep) arrays_.asleep->download(asleep);
    states_.resize(order_.size());
    for (size_t k = 0; k < order_.size(); ++k) {
        const size_t i = size_t(order_[k]);
        CubeSystem::State& o = states_[k];
        std::copy_n(&position[3 * i], 3, o.position), std::copy_n(&orientation[4 * i], 4, o.orientation);
        std::copy_n(&state[kStateFloats * i], 3, o.velocity), std::copy_n(&state[kStateFloats * i + 3], 3, o.spin); // скорость и вращение — начало записи
        o.asleep = i < asleep.size() && asleep[i] != 0;
    }
    fresh_ = true;
    return states_;
}

// Тело тронуто снаружи: счёт его покоя — меньше нуля, и ближайший шаг будит его остров (SleepKernels.cu). Неподвижное тело
// опора кому угодно: тронуты все.
void CubeBodies::disturb(int body) {
    if (!arrays_.rest) return;
    const size_t place = size_t(order_[size_t(body)]);
    const std::vector<float> touched(place < size_t(dynamic_) ? 1 : size_t(dynamic_), -1.0f);
    arrays_.rest->upload(touched.data(), place < size_t(dynamic_) ? place : 0, touched.size());
}

void CubeBodies::setVelocity(int body, Vector3 velocity, Vector3 spin) {
    CubeSystem::State& s = mirror(body);
    if (order_[size_t(body)] >= dynamic_) throw std::runtime_error("CubeBodies: неподвижному телу скорость не задают — объявите его ведомым (CubeSystem: led)");
    store(s.velocity, velocity), store(s.spin, spin);
    const float record[6] = {s.velocity[0], s.velocity[1], s.velocity[2], s.spin[0], s.spin[1], s.spin[2]};
    arrays_.state.upload(record, size_t(kStateFloats) * size_t(order_[size_t(body)]), 6);
    if (std::any_of(record, record + 6, [](float v) { return v != 0; })) disturb(body); // остановка стоящего никого не будит
}

void CubeBodies::setPose(int body, Vector3 position, Quaternion orientation) {
    CubeSystem::State& s = mirror(body);
    const Quaternion q = orientation.unit();
    const float turn[4] = {float(q.w), float(q.x), float(q.y), float(q.z)};
    store(s.position, position), std::copy_n(turn, 4, s.orientation);
    const size_t i = size_t(order_[size_t(body)]);
    arrays_.position.upload(s.position, 3 * i, 3), arrays_.orientation.upload(s.orientation, 4 * i, 4), moved_ = true;
    disturb(body);
}

void CubeBodies::leadTo(int body, Vector3 position, Quaternion orientation, Real dt) {
    const CubeSystem::State& s = mirror(body);
    if (order_[size_t(body)] >= dynamic_ || inverseMass_[size_t(body)] != 0) throw std::runtime_error("CubeBodies: в позу ведут только ведомое тело (CubeSystem: led)");
    setVelocity(body, (1 / dt) * (position - vectorOf(s.position)), (1 / dt) * turnBetween(turnOf(s.orientation), orientation));
}

CubeBodies::Wrench CubeBodies::wrenchAt(int body, Vector3 linear, Vector3 point) {
    return {linear, (point - vectorOf(mirror(body).position)).cross(linear)};
}

void CubeBodies::applyForce(int body, const Wrench& wrench) {
    if (inverseMass_.at(size_t(body)) == 0) return;
    if (wrench_.empty()) wrench_.assign(6 * size_t(dynamic_), 0.0f);
    float* sum = &wrench_[6 * size_t(order_[size_t(body)])];
    const Real add[6] = {wrench.linear.x, wrench.linear.y, wrench.linear.z, wrench.angular.x, wrench.angular.y, wrench.angular.z};
    for (int k = 0; k < 6; ++k) sum[k] += float(add[k]);
    forced_ = true, disturb(body);
}

void CubeBodies::applyImpulse(int body, const Wrench& wrench) {
    const Real inverseMass = inverseMass_.at(size_t(body));
    if (inverseMass == 0) return;
    const CubeSystem::State& s = mirror(body);
    const Quaternion q = turnOf(s.orientation);
    const Vector3 turned = q.rotate(inverseInertia_[size_t(body)].scaled(q.rotateInverse(wrench.angular))); // I⁻¹ L в мировых осях
    setVelocity(body, vectorOf(s.velocity) + inverseMass * wrench.linear, vectorOf(s.spin) + turned);
}

void CubeBodies::blast(Vector3 center, Real radius, Real speed) {
    float at[3], reach = float(radius), push = float(speed);
    store(at, center);
    void* arguments[] = {rigid_, at, &reach, &push};
    device_.launch(blast_, dynamic_, arguments), fresh_ = false;
}

bool CubeBodies::begin() {
    if (forced_ && !onDevice_) onDevice_ = std::make_unique<DeviceArray<float>>(device_, wrench_.size());
    if (forced_) onDevice_->upload(wrench_);
    return std::exchange(moved_, false);
}

void CubeBodies::pinIslands(void* parent, void* touched, void* pairsIn, int limit) {
    if (!forced_) return;
    void* arguments[] = {onDevice_->argument(), &dynamic_, parent, touched, pairsIn, &limit};
    device_.launch(pin_, dynamic_, arguments);
}

void CubeBodies::push(float h) {
    if (!forced_) return;
    void* arguments[] = {rigid_, onDevice_->argument(), &h};
    device_.launch(apply_, dynamic_, arguments);
}

void CubeBodies::end() {
    if (forced_) std::fill(wrench_.begin(), wrench_.end(), 0.0f), forced_ = false;
    fresh_ = false;
}

} // namespace kp::gpu
