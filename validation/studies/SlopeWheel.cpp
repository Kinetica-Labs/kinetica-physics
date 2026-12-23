// Колесо на склоне: сплошной цилиндр радиуса r катится без проскальзывания, a = (2/3) g sin θ, за время t путь
// s = g sin θ t² / 3 (θ = 10°, t = 1 с: 56,79 см). Рядом — призмы из 24 и 16 граней того же радиуса: так колесо передаёт
// редактор в шаг M и в массовый режим. Склон задан наклоном тяжести, пол ровный. Строка на форму и шаг: путь, доля от
// точного, проскальзывание v − ω r в конце.
//
//   study-slope-wheel [секунды, по умолчанию 1]

#include <world/World.h>

#include <cstdio>
#include <cstdlib>
#include <vector>

using namespace kp;

namespace {

constexpr Real kRadius = Real(0.1), kHalfWidth = Real(0.025), kDensity = 1000, kFriction = 1, kGravity = Real(9.81);
constexpr Real kPi = Real(3.14159265358979323846), kAngle = 10 * kPi / 180;

// Призма из faces боковых граней, лежит гранью на полу; ось — z мира.
Body prism(int faces) {
    std::vector<Vector3> points;
    for (int k = 0; k < faces; ++k)
        for (const Real z : {-kHalfWidth, kHalfWidth}) {
            const SinCos turn = sinCos(2 * kPi * (Real(k) + Real(0.5)) / Real(faces) - kPi / 2);
            points.push_back({kRadius * turn.cos, kRadius * turn.sin, z});
        }
    return Body::hull(points, kDensity, {0, kRadius * sinCos(kPi / Real(faces)).cos + Real(5e-5), 0});
}

// Цилиндр вдоль своей оси y, повёрнутый на бок: ось — z мира.
Body wheel() {
    Body body = Body::cylinder(kHalfWidth, kRadius, kDensity, {0, kRadius + Real(5e-5), 0});
    body.orientation = Quaternion{1, 1, 0, 0}.unit();
    return body;
}

struct Way {
    const char* name;
    bool realtime, box3d;
    int substeps;
};

void roll(const char* shape, Body body, const Way& way, Real seconds) {
    World world;
    world.gravity = {kGravity * sinCos(kAngle).sin, -kGravity * sinCos(kAngle).cos, 0};
    Body floor = Body::box({50, Real(0.5), 50}, 0, {0, Real(-0.5), 0});
    floor.friction = kFriction, body.friction = kFriction;
    world.addBody(floor);
    const BodyId id = world.addBody(body);
    world.realtime = way.realtime, world.box3d = way.box3d, world.soft.substeps = way.substeps;
    const int frames = int(seconds * 60 + Real(0.5));
    for (int i = 0; i < frames; ++i) world.step(Real(1) / 60);
    const Body& now = world.body(id);
    const Real exact = kGravity * sinCos(kAngle).sin * seconds * seconds / 3, along = now.position.x;
    const Real slip = now.linearVelocity().x + now.angularVelocity().z * kRadius; // качение вниз: ω_z < 0
    std::printf("%-12s %-16s %7.2f см  %6.3f точного  проскальзывание %+.4f м/с\n", shape, way.name, double(100 * along),
                double(along / exact), double(slip));
}

} // namespace

int main(int argc, char** argv) {
    const Real seconds = argc > 1 ? Real(std::atof(argv[1])) : 1;
    std::printf("точно: %.2f см за %.2f с\n", double(100 * kGravity * sinCos(kAngle).sin * seconds * seconds / 3), double(seconds));
    const Way ways[] = {{"точный", false, false, 4}, {"M, 4 подшага", true, true, 4}, {"M, 32 подшага", true, true, 32},
                        {"K, 4 подшага", true, false, 4}};
    for (const Way& way : ways) roll("цилиндр", wheel(), way, seconds);
    for (const Way& way : ways) roll("призма 24", prism(24), way, seconds);
    for (const Way& way : ways) roll("призма 16", prism(16), way, seconds);
    return 0;
}
