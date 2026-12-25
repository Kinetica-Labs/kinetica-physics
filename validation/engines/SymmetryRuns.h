#pragma once
// Симметрии механики. Если всю сцену сдвинуть, повернуть, отразить, везти с постоянной скоростью, утяжелить, перенумеровать её тела или
// увеличить в λ раз вместе со временем (√λ), движение останется тем же. Прибор ведёт сцену и её образ порознь, возвращает образ обратно и
// меряет расхождение вершин. У точной механики — ноль; у движка — его выделенные оси, скрытые размеры и порядок обхода.

#include "HardRuns.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace hard {

struct Symmetry {
    const char* key;
    double scale = 1, weight = 1;       // длины × scale, массы × weight
    int parts = 1;                      // кадр — столькими шагами: Φ(h) = Φ(h / 2) Φ(h / 2)
    bool mirror = false, reversed = false; // x → −x; тела в обратном порядке
    kp::Vector3 turn{}, shift{}, drive{};  // поворот, рад; сдвиг, м; скорость всей сцены, м/с
};

inline const std::vector<Symmetry>& symmetries() {
    static const std::vector<Symmetry> all = [] {
        std::vector<Symmetry> list{{"repeat"}, {"shift"}, {"quarter-turn"}, {"turn"}, {"mirror"}, {"drive"}, {"heavy"}, {"light"}, {"big"}, {"small"}, {"reversed"}, {"halves"}};
        list[1].shift = {1000, 0, -500}, list[2].turn = {0, kp::kPi / 2, 0}, list[3].turn = {0.3, 0.7, -0.4};
        list[4].mirror = true, list[5].drive = {3, 0, 2}, list[6].weight = 1000, list[7].weight = 0.001;
        list[8].scale = 10, list[9].scale = 0.1, list[10].reversed = true, list[11].parts = 2;
        return list;
    }();
    return all;
}

// Бруски в движении: скольжение с остановкой, падение с вращением на ребро и удар по столбику из двух.
inline kp::World thrown(double) {
    using kp::Body;
    kp::World world;
    world.addBody(Body::box({5, 0.5, 5}, 0, {0, -0.5, 0}));
    const auto add = [&](kp::Vector3 half, kp::Vector3 at, kp::Vector3 speed, kp::Vector3 spin) {
        Body body = Body::box(half, 1000, at);
        body.friction = 0.4;
        body.linearMomentum = (1 / body.mass.inverseMass) * speed;
        body.angularMomentum = {spin.x / body.mass.inverseInertia.x, spin.y / body.mass.inverseInertia.y, spin.z / body.mass.inverseInertia.z};
        world.addBody(body);
    };
    add({0.1, 0.05, 0.08}, {-2, 0.05, 1}, {3, 0, 1}, {0, 2, 0});
    add({0.1, 0.06, 0.15}, {0, 0.6, -1}, {1, 0, -0.5}, {3, 1, -4});
    add({0.1, 0.1, 0.1}, {1, 0.1, 1}, {}, {}), add({0.1, 0.1, 0.1}, {1, 0.3, 1}, {}, {});
    add({0.05, 0.05, 0.05}, {0.3, 0.32, 1.02}, {4, 0.5, 0}, {});
    return world;
}

// Дождь: четыре столбика по 20 кубов падают на пол, как в сцене окна из 2000 кубов. Уход — вбок от своей оси.
inline kp::World rain(double) {
    using kp::Body;
    kp::World world;
    world.addBody(Body::box({5, 0.5, 5}, 0, {0, -0.5, 0}));
    for (int layer = 0; layer < 20; ++layer)
        for (double z : {-0.1875, 0.1875})
            for (double x : {-0.1875, 0.1875}) world.addBody(Body::box({0.125, 0.125, 0.125}, 64, {kp::Real(x), kp::Real(1.125 + 0.375 * layer), kp::Real(z)}));
    return world;
}
inline double sideways(const kp::World& start, const kp::World& now) {
    double most = 0;
    for (size_t i = 0; i < now.bodies().size(); ++i) {
        const kp::Vector3 gone = now.bodies()[i].position - start.bodies()[i].position;
        most = std::max(most, std::hypot(double(gone.x), double(gone.z)));
    }
    return most;
}

inline kp::Vector3 mirrored(kp::Vector3 v, bool mirror) { return mirror ? kp::Vector3{-v.x, v.y, v.z} : v; }
inline const std::vector<kp::Vector3>& verticesOf(const kp::Body& body) { return body.shape->hull()->vertices(); }

// Образ тела: у отражённого и увеличенного — новая оболочка из точек образа и та же плотность (× weight).
inline kp::Body imageOf(const kp::Body& body, const Symmetry& g) {
    const kp::Quaternion turn = kp::Quaternion::fromRotationVector(g.turn);
    const auto place = [&](kp::Vector3 p) { return kp::Real(g.scale) * turn.rotate(mirrored(p, g.mirror)) + g.shift; };
    const kp::Vector3 spin = mirrored(body.angularVelocity(), g.mirror), speed = kp::Real(std::sqrt(g.scale)) * turn.rotate(mirrored(body.linearVelocity(), g.mirror)) + g.drive;
    const kp::Vector3 turning = kp::Real((g.mirror ? -1 : 1) / std::sqrt(g.scale)) * turn.rotate(spin);
    kp::Body image = body;
    if (g.mirror || g.scale != 1) {
        std::vector<kp::Vector3> points;
        for (const kp::Vector3& vertex : verticesOf(body)) points.push_back(place(body.position + body.orientation.rotate(vertex)));
        const double grown = g.scale * g.scale * g.scale;
        const kp::Real density = body.isStatic() ? kp::Real(0) : kp::Real(grown / double(body.mass.inverseMass)) * kp::Body::hull(points, 1).mass.inverseMass;
        image = kp::Body::hull(points, density), image.friction = body.friction, image.restitution = body.restitution;
    } else {
        image.position = place(body.position), image.orientation = (turn * body.orientation).unit();
    }
    if (body.isStatic()) return image.drivenVelocity = speed, image.drivenSpin = turning, image;
    image.mass.inverseMass /= kp::Real(g.weight), image.mass.inverseInertia = kp::Real(1 / g.weight) * image.mass.inverseInertia;
    const kp::Vector3 local = image.orientation.rotateInverse(turning), inverse = image.mass.inverseInertia;
    image.linearMomentum = (1 / image.mass.inverseMass) * speed;
    image.angularMomentum = image.orientation.rotate({local.x / inverse.x, local.y / inverse.y, local.z / inverse.z});
    return image;
}

inline kp::World imageOf(const kp::World& world, const Symmetry& g) {
    kp::World image = world;
    const int count = int(world.bodies().size());
    image.gravity = kp::Quaternion::fromRotationVector(g.turn).rotate(mirrored(world.gravity, g.mirror));
    for (int i = 0; i < count; ++i) image.body(kp::BodyId(g.reversed ? count - 1 - i : i)) = imageOf(world.bodies()[size_t(i)], g);
    return image;
}

// Образ в момент time (своё время образа), возвращённый к исходной сцене: поворот тел берётся от начала.
inline kp::World back(const kp::World& now, const kp::World& imageStart, const kp::World& start, const Symmetry& g, double time) {
    kp::World world = start;
    const kp::Quaternion turn = kp::Quaternion::fromRotationVector(g.turn);
    const size_t count = start.bodies().size();
    for (size_t i = 0; i < count; ++i) {
        const size_t place = g.reversed ? count - 1 - i : i;
        const kp::Body& body = now.bodies()[place];
        kp::Body& to = world.body(kp::BodyId(int(i)));
        to.position = kp::Real(1 / g.scale) * mirrored(turn.rotateInverse(body.position - g.shift - kp::Real(time) * g.drive), g.mirror);
        kp::Quaternion swept = turn.conjugate() * (body.orientation * imageStart.bodies()[place].orientation.conjugate()) * turn;
        if (g.mirror) swept.y = -swept.y, swept.z = -swept.z;
        to.orientation = (swept * start.bodies()[i].orientation).unit();
    }
    return world;
}

// Наибольшее расхождение вершин двух миров, м.
inline double apart(const kp::World& one, const kp::World& other) {
    double most = 0;
    for (size_t i = 0; i < one.bodies().size(); ++i) {
        const kp::Body &a = one.bodies()[i], &b = other.bodies()[i];
        for (const kp::Vector3& vertex : verticesOf(a))
            most = std::max(most, double((a.position + a.orientation.rotate(vertex) - b.position - b.orientation.rotate(vertex)).length()));
    }
    return most;
}

// Сцена и её образ — seconds секунд; строка: расхождение и сколько ушли от начала сама сцена и образ.
inline void compareImage(const char* engine, const Engine& make, const HardScene& scene, const Symmetry& g, double seconds) {
    const kp::World start = scene.build(1.1), imageStart = imageOf(start, g);
    kp::World plain = start, image = imageStart;
    const Stepper step = make(plain), stepImage = make(image);
    const double frame = 1.0 / 60, imageFrame = frame * std::sqrt(g.scale);
    double gap = 0, last = 0, moved = 0, imageMoved = 0;
    for (int k = 1; k <= int(seconds * 60 + 0.5); ++k) {
        step(plain, frame);
        for (int part = 0; part < g.parts; ++part) stepImage(image, imageFrame / g.parts);
        const kp::World returned = back(image, imageStart, start, g, k * imageFrame);
        last = apart(plain, returned), gap = std::max(gap, last), moved = std::max(moved, scene.moved(start, plain)), imageMoved = std::max(imageMoved, scene.moved(start, returned));
    }
    const auto millimetres = [](double metres) { return metres < 1e6 ? 1e3 * metres : 1e9; }; // нечисло — тоже 1e9
    std::printf("{\"engine\": \"%s\", \"scene\": \"%s\", \"symmetry\": \"%s\", \"gap_mm\": %.4g, \"end_mm\": %.4g, \"moved_mm\": %.4g, \"image_moved_mm\": %.4g, \"limit_mm\": %.4g}\n",
                engine, scene.key, g.key, millimetres(gap), millimetres(last), millimetres(moved), millimetres(imageMoved), 1e3 * scene.limit);
    std::fflush(stdout);
}

inline void compareSymmetries(const char* engine, const Engine& make, const HardScene& scene) {
    for (const Symmetry& g : symmetries()) compareImage(engine, make, scene, g, 3);
}

} // namespace hard
