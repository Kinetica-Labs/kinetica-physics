// Фасад на Си: переводит номера и числа в тела и сочленения мира и не выпускает наружу ни одного исключения.

#include "kphysics.h"

#include <kphysics.hpp>

#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

using namespace kp;

struct kp_world {
    World world;
    std::vector<Joint*> joints; // место — номер сочленения без единицы; убранное — nullptr
};

namespace {

thread_local std::string lastError;

// Выполняет действие. Что бы в нём ни случилось, наружу выходит ответ: при ошибке — нулевой.
template<class Action> auto guarded(const Action& action) noexcept -> decltype(action()) {
    try {
        lastError.clear();
        return action();
    } catch (const std::exception& error) {
        lastError = error.what();
    } catch (...) {
        lastError = "неизвестная ошибка";
    }
    return {};
}

// То же для действия без ответа: 1 — удалось, 0 — нет.
template<class Action> int succeeded(const Action& action) noexcept {
    return guarded([&] {
        action();
        return 1;
    });
}

void require(bool condition, const char* otherwise) {
    if (!condition) throw std::invalid_argument(otherwise);
}

Real finite(double value, const char* otherwise) {
    require(isFinite(value), otherwise);
    return value;
}
Real positive(double value, const char* otherwise) {
    require(isFinite(value) && value > 0, otherwise);
    return value;
}
Real notNegative(double value, const char* otherwise) {
    require(isFinite(value) && value >= 0, otherwise);
    return value;
}
Vector3 finite(kp_vec3 v) {
    const char* const otherwise = "вектор: нужны три конечных числа";
    return {finite(v.x, otherwise), finite(v.y, otherwise), finite(v.z, otherwise)};
}
Vector3 axisFrom(kp_vec3 v) {
    const Vector3 axis = finite(v);
    require(isFinite(axis.length()) && axis.length() > 0, "ось сочленения: нужен ненулевой вектор");
    return axis;
}
kp_vec3 toC(Vector3 v) { return {v.x, v.y, v.z}; }

template<class Handle> Handle& existing(Handle* world) {
    require(world != nullptr, "мира нет: передан NULL");
    return *world;
}

// Номер тела — место и поколение в одном числе; единица прибавлена, чтобы ноль остался пустым номером.
kp_body toC(BodyId id) { return {(std::uint64_t(id.generation()) << 32 | std::uint32_t(int(id))) + 1}; }

BodyId fromC(kp_body body) {
    const std::uint64_t packed = body.id - 1;
    return BodyId(int(packed & 0xffffffff), int(packed >> 32));
}
bool contains(const kp_world& handle, kp_body body) {
    return body.id != 0 && int(fromC(body)) >= 0 && handle.world.contains(fromC(body));
}
BodyId idOf(const kp_world& handle, kp_body body) {
    require(contains(handle, body), "такого тела в мире нет");
    return fromC(body);
}
Body& bodyOf(kp_world* world, kp_body body) { return existing(world).world.body(idOf(*world, body)); }
const Body& bodyOf(const kp_world* world, kp_body body) { return existing(world).world.body(idOf(*world, body)); }

Joint& jointOf(const kp_world* world, kp_joint joint) {
    const std::vector<Joint*>& joints = existing(world).joints;
    require(joint.id != 0 && joint.id <= joints.size() && joints[joint.id - 1], "такого сочленения в мире нет");
    return *joints[joint.id - 1];
}
SingleFreedomJoint& freedomOf(const kp_world* world, kp_joint joint) {
    auto* const freedom = dynamic_cast<SingleFreedomJoint*>(&jointOf(world, joint));
    require(freedom != nullptr, "пределы, мотор и координата есть только у шарнира и ползуна");
    return *freedom;
}

// Тело заданной массы. Масса растёт как плотность, поэтому нужную плотность даёт масса тела плотности один.
template<class Make> kp_body addOfMass(kp_world* world, double mass, const Make& make) {
    notNegative(mass, "масса тела: нужно число не меньше нуля");
    World& target = existing(world).world;
    const Body body = make(mass > 0 ? mass * make(1).mass.inverseMass : Real(0));
    const Real inverse = body.mass.inverseMass;
    require(mass == 0 || (isFinite(inverse) && inverse > 0), "размеры и масса тела слишком велики или малы");
    return toC(target.addBody(body));
}

template<class Add> kp_joint connect(kp_world* world, kp_body a, kp_body b, const Add& add) {
    kp_world& handle = existing(world);
    const BodyId first = idOf(handle, a);
    const BodyId second = idOf(handle, b);
    require(first != second, "сочленение: нужны два разных тела");
    handle.joints.push_back(nullptr);
    handle.joints.back() = &add(handle.world, first, second);
    return {handle.joints.size()};
}

// Без AVX2 первая же широкая команда оборвала бы программу: лучше отказать словами.
bool processorFits() {
#if defined(__x86_64__)
    return __builtin_cpu_supports("avx2");
#else
    return true;
#endif
}

} // namespace

const char* kp_error(void) { return lastError.c_str(); }

// ---------------------------------------------------------------------------------------------------------------- мир

kp_world* kp_world_create(kp_step_method method) {
    return guarded([&] {
        require(method == KP_EXACT || method == KP_REALTIME, "такого шага нет");
        require(processorFits(), "процессору не хватает команд AVX2");
        auto* const handle = new kp_world;
        handle->world.method = method == KP_EXACT ? StepMethod::Exact : StepMethod::Realtime;
        return handle;
    });
}

void kp_world_destroy(kp_world* world) { delete world; }

int kp_set_gravity(kp_world* world, kp_vec3 gravity) {
    return succeeded([&] { existing(world).world.gravity = finite(gravity); });
}

int kp_step(kp_world* world, double seconds) {
    return succeeded([&] { existing(world).world.step(positive(seconds, "шаг: нужно число секунд больше нуля")); });
}

// --------------------------------------------------------------------------------------------------------------- тела

kp_body kp_add_box(kp_world* world, kp_vec3 half_extents, double mass, kp_vec3 position) {
    return guarded([&] {
        const Vector3 half = finite(half_extents);
        require(half.x > 0 && half.y > 0 && half.z > 0, "брусок: размеры должны быть больше нуля");
        const Vector3 at = finite(position);
        return addOfMass(world, mass, [&](Real density) { return Body::box(half, density, at); });
    });
}

kp_body kp_add_sphere(kp_world* world, double radius, double mass, kp_vec3 position) {
    return guarded([&] {
        positive(radius, "шар: радиус должен быть больше нуля");
        const Vector3 at = finite(position);
        return addOfMass(world, mass, [&](Real density) { return Body::sphere(radius, density, at); });
    });
}

kp_body kp_add_capsule(kp_world* world, double half_length, double radius, double mass, kp_vec3 position) {
    return guarded([&] {
        positive(half_length, "капсула: длина должна быть больше нуля");
        positive(radius, "капсула: радиус должен быть больше нуля");
        const Vector3 at = finite(position);
        return addOfMass(world, mass, [&](Real density) { return Body::capsule(half_length, radius, density, at); });
    });
}

kp_body kp_add_cylinder(kp_world* world, double half_height, double radius, double mass, kp_vec3 position) {
    return guarded([&] {
        positive(half_height, "цилиндр: высота должна быть больше нуля");
        positive(radius, "цилиндр: радиус должен быть больше нуля");
        const Vector3 at = finite(position);
        return addOfMass(world, mass, [&](Real density) { return Body::cylinder(half_height, radius, density, at); });
    });
}

kp_body kp_add_hull(kp_world* world, const kp_vec3* points, size_t count, double mass, kp_vec3 position) {
    return guarded([&] {
        require(points != nullptr, "выпуклая оболочка: точек нет");
        std::vector<Vector3> corners;
        for (size_t i = 0; i < count; ++i) corners.push_back(finite(points[i]));
        const Vector3 at = finite(position);
        return addOfMass(world, mass, [&](Real density) { return Body::hull(corners, density, at); });
    });
}

int kp_remove_body(kp_world* world, kp_body body) {
    return succeeded([&] {
        const BodyId id = idOf(existing(world), body);
        for (Joint*& joint : world->joints) // сочленения уходят вместе с телом
            if (joint && (joint->a == int(id) || joint->b == int(id))) joint = nullptr;
        world->world.removeBody(id);
    });
}

int kp_contains(const kp_world* world, kp_body body) {
    return guarded([&] { return contains(existing(world), body) ? 1 : 0; });
}

// ----------------------------------------------------------------------------------------------------------- движение

kp_vec3 kp_position(const kp_world* world, kp_body body) {
    return guarded([&] { return toC(bodyOf(world, body).position); });
}

kp_quat kp_orientation(const kp_world* world, kp_body body) {
    return guarded([&] {
        const Quaternion q = bodyOf(world, body).orientation;
        return kp_quat{q.w, q.x, q.y, q.z};
    });
}

kp_vec3 kp_velocity(const kp_world* world, kp_body body) {
    return guarded([&] { return toC(bodyOf(world, body).linearVelocity()); });
}

kp_vec3 kp_spin(const kp_world* world, kp_body body) {
    return guarded([&] { return toC(bodyOf(world, body).angularVelocity()); });
}

int kp_set_pose(kp_world* world, kp_body body, kp_vec3 position, kp_quat orientation) {
    return succeeded([&] {
        const Quaternion turned = Quaternion{orientation.w, orientation.x, orientation.y, orientation.z}.unit();
        const Real sum = turned.w + turned.x + turned.y + turned.z; // у нулевого или бесконечного поворота — не число
        require(isFinite(sum), "поворот: нужен ненулевой кватернион из конечных чисел");
        const Vector3 at = finite(position);
        Body& moved = bodyOf(world, body);
        moved.position = at;
        moved.orientation = turned;
    });
}

// Тело помнит импульсы: p = m v, L = I ω. Тензор I диагонален в осях тела, поэтому ω переходит туда и обратно.
int kp_set_velocity(kp_world* world, kp_body body, kp_vec3 velocity, kp_vec3 spin) {
    return succeeded([&] {
        const Vector3 v = finite(velocity);
        const Vector3 omega = finite(spin);
        Body& moved = bodyOf(world, body);
        if (moved.hasInfiniteMass()) {
            moved.drivenVelocity = v;
            moved.drivenSpin = omega;
            return;
        }
        const Vector3 inverse = moved.mass.inverseInertia;
        const Vector3 own = moved.orientation.rotateInverse(omega);
        moved.linearMomentum = (1 / moved.mass.inverseMass) * v;
        moved.angularMomentum = moved.orientation.rotate({own.x / inverse.x, own.y / inverse.y, own.z / inverse.z});
    });
}

int kp_set_surface(kp_world* world, kp_body body, double friction, double restitution) {
    return succeeded([&] {
        notNegative(friction, "трение: нужно число не меньше нуля");
        require(restitution >= 0 && restitution <= 1, "отскок: нужно число от 0 до 1");
        Body& touched = bodyOf(world, body);
        touched.friction = friction;
        touched.restitution = restitution;
    });
}

int kp_apply_impulse(kp_world* world, kp_body body, kp_vec3 impulse, kp_vec3 point) {
    return succeeded([&] { applyImpulse(bodyOf(world, body), finite(impulse), finite(point)); });
}

int kp_apply_force(kp_world* world, kp_body body, kp_vec3 force, kp_vec3 point) {
    return succeeded([&] { applyForce(bodyOf(world, body), finite(force), finite(point)); });
}

int kp_apply_torque(kp_world* world, kp_body body, kp_vec3 torque) {
    return succeeded([&] { applyTorque(bodyOf(world, body), finite(torque)); });
}

// --------------------------------------------------------------------------------------------------------- сочленения

kp_joint kp_add_ball_joint(kp_world* world, kp_body a, kp_body b, kp_vec3 anchor) {
    return guarded([&] {
        const Vector3 at = finite(anchor);
        return connect(world, a, b, [&](World& w, BodyId i, BodyId j) -> Joint& { return addBallJoint(w, i, j, at); });
    });
}

kp_joint kp_add_hinge(kp_world* world, kp_body a, kp_body b, kp_vec3 anchor, kp_vec3 axis) {
    return guarded([&] {
        const Vector3 at = finite(anchor);
        const Vector3 along = axisFrom(axis);
        return connect(world, a, b,
                       [&](World& w, BodyId i, BodyId j) -> Joint& { return addHinge(w, i, j, at, along); });
    });
}

kp_joint kp_add_slider(kp_world* world, kp_body a, kp_body b, kp_vec3 anchor, kp_vec3 axis) {
    return guarded([&] {
        const Vector3 at = finite(anchor);
        const Vector3 along = axisFrom(axis);
        return connect(world, a, b,
                       [&](World& w, BodyId i, BodyId j) -> Joint& { return addSlider(w, i, j, at, along); });
    });
}

kp_joint kp_add_weld(kp_world* world, kp_body a, kp_body b, kp_vec3 anchor) {
    return guarded([&] {
        const Vector3 at = finite(anchor);
        return connect(world, a, b, [&](World& w, BodyId i, BodyId j) -> Joint& { return addWeld(w, i, j, at); });
    });
}

int kp_remove_joint(kp_world* world, kp_joint joint) {
    return succeeded([&] {
        const Joint& removed = jointOf(world, joint);
        world->joints[joint.id - 1] = nullptr;
        world->world.removeJoint(removed);
    });
}

double kp_coordinate(const kp_world* world, kp_joint joint) {
    return guarded([&]() -> double { return coordinate(existing(world).world, freedomOf(world, joint)); });
}

int kp_set_limits(kp_world* world, kp_joint joint, double lower, double upper) {
    return succeeded([&] {
        require(lower <= upper, "пределы хода: нижний должен быть не больше верхнего");
        SingleFreedomJoint& freedom = freedomOf(world, joint);
        freedom.lower = lower;
        freedom.upper = upper;
    });
}

int kp_set_motor(kp_world* world, kp_joint joint, double speed, double strength) {
    return succeeded([&] {
        finite(speed, "мотор: скорость должна быть конечной");
        require(strength >= 0, "мотор: сила должна быть не меньше нуля");
        SingleFreedomJoint& freedom = freedomOf(world, joint);
        freedom.holdSpeed = strength > 0;
        freedom.driveSpeed = speed;
        freedom.driveStrength = strength > 0 ? strength : std::numeric_limits<Real>::infinity();
    });
}
