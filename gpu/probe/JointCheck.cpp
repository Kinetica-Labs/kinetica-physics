// gpu-joints — сочленения роботов в массовом режиме (CubeSystem) против точных ответов, на том устройстве, что выбрано
// запуском (карта или KP_DEVICE=cpu). Сочленения — классы движка как есть (joints/*.h): координата и её знак — те же, что у
// процессорного шага (coordinate(): тело b относительно тела a). Куб с ребром 0,2 м: масса m = 8 кг, момент инерции
// I = m (0,2² + 0,2²) / 12 = 0,05333 кг·м². Кадр 1/60 с, 8 подшагов (h = 1/480 с). Допуски записаны до прогона:
//   привод шарнира без предела момента держит скорость 5 рад/с вокруг оси рамки, куда бы она ни смотрела — 0,5 %;
//   привод с пределом момента τ = 0,02 Н·м разгоняет: ω = τ t / I, угол τ t² / 2I — 1 % (неявный шаг даёт +h / t = 0,2 %);
//   шарнир двух свободных тел: скорость b относительно a равна заданной, момент импульса пары нулевой — 0,5 % заданной;
//   предел хода шарнира: привод прижимает к пределу, угол равен пределу — 2 мрад, скорость меньше 0,01 рад/с;
//   ползун по отвесу без привода — свободное падение: ход −g t² / 2 — 1 %, уход вбок меньше 0,1 мм;
//   ползун поперёк тяжести, точка сочленения в 0,3 м от центра: ход v t — 0,5 %, осадка меньше 3 мм, наклон меньше 10 мрад
//     (связь мягкая, 60 Гц: расчётный наклон m g · 0,3 / (I ω²) = 3 мрад);
//   привод ползуна: скорость 0,5 м/с против тяжести — 0,5 %; с пределом силы 100 Н: v = F t / m — 1 %;
//   ползун двух свободных тел, привод 8 Н: импульс и момент импульса пары нулевые — 0,01 кг·м/с и кг·м²/с (доли процента от
//     импульса одного тела: он больше F t = 4 кг·м/с — пара ещё и закручивается);
//   пределы хода ползуна ±0,06 м (подвеска): тело лежит на нижнем — 0,5 мм, скорость меньше 1 мм/с;
//   рамки, заданные врозь (0,1 м и 0,3 рад): тела сходятся — точки ближе 1 мм, оси ближе 2 мрад;
//   привод на ходу (setDrive): включён — 5 рад/с, выключен — скорость остаётся, обратный — −2 рад/с; 0,5 %; привод,
//     выключенный под нагрузкой (упирался в предел момента 0,02 Н·м), больше не разгоняет: скорость остаётся τ t / I — 1 %;
//   машинка сцены cars (CubeScenes.h) на полу — кузов на четырёх моторных колёсах-24-гранниках радиусом 0,15 м, привод
//     держит ω = −v / 0,15 при v = 1 м/с: без проскальзывания кузов едет v sin(π/24) / (π/24) = 0,9971 м/с — 2 %; высота
//     кузова 0,25 м — 5 мм; увод вбок за секунду меньше 5 мм;
//   чего режим не умеет (пружина сочленения, тяга) — отказ со словами, а не угаданный ответ.
// Код выхода — число отказов.

#include "CubeScenes.h"
#include "CubeSystem.h"
#include "../../tests/Check.h"

#include <joints/DistanceJoint.h>
#include <joints/FixedJoint.h>
#include <joints/HingeJoint.h>
#include <joints/SliderJoint.h>
#include <world/WorldJoints.h>

#include <cmath>
#include <limits>
#include <stdexcept>

using namespace kp;
using kp::gpu::CubeSystem;

namespace {

constexpr double kInertia = 8 * (0.04 + 0.04) / 12, kGravity = 9.81;

// Сцена: неподвижная опора (тело 0) и кубы; после прогона — тела в новых позах и их скорости.
struct Rig {
    std::vector<Body> bodies{Body::box({0.1, 0.1, 0.1}, 0, {0, -5, 0})};
    JointSet joints;
    CubeSystem::Settings settings;
    std::vector<Vector3> velocity, spin;

    Rig(bool gravity) { settings.substeps = 8, settings.gravity[1] = gravity ? -float(kGravity) : 0; }
    int cube(Vector3 at) { return bodies.push_back(Body::box({0.1, 0.1, 0.1}, 1000, at)), int(bodies.size()) - 1; }
    template <class Kind, class... Axis> Kind& join(int a, int b, Vector3 anchor, Axis... axis) { // ось — у шарнира и ползуна
        return joints.add(Kind(a, bodies[size_t(a)], b, bodies[size_t(b)], anchor, axis...));
    }
    void read(const CubeSystem& cubes) {
        const auto states = cubes.states();
        velocity.clear(), spin.clear();
        for (size_t i = 0; i < states.size(); ++i) {
            const CubeSystem::State& s = states[i];
            bodies[i].position = {s.position[0], s.position[1], s.position[2]};
            bodies[i].orientation = {s.orientation[0], s.orientation[1], s.orientation[2], s.orientation[3]};
            velocity.push_back({s.velocity[0], s.velocity[1], s.velocity[2]}), spin.push_back({s.spin[0], s.spin[1], s.spin[2]});
        }
    }
    void run(int frames) {
        CubeSystem cubes(bodies, settings, joints);
        for (int frame = 0; frame < frames; ++frame) cubes.step(1.0f / 60);
        read(cubes);
    }
    double coordinate() const { return double(joints[0].singleFreedom()->coordinate(bodies)); }
};

// Колесо на шарнире у опоры: ось axis, привод скорости speed с пределом момента strength.
Rig wheel(Vector3 axis, Real speed, Real strength) {
    Rig rig(false);
    HingeJoint& hinge = rig.join<HingeJoint>(0, rig.cube({0, 1, 0}), {0, 1, 0}, axis);
    hinge.holdSpeed = true, hinge.driveSpeed = speed, hinge.driveStrength = strength;
    return rig;
}

// Куб на ползуне у опоры: ось axis через точку anchor.
Rig slide(bool gravity, Vector3 axis, Vector3 anchor = {0, 1, 0}) {
    Rig rig(gravity);
    rig.join<SliderJoint>(0, rig.cube({0, 1, 0}), anchor, axis);
    return rig;
}
SliderJoint& sliderOf(Rig& rig) { return static_cast<SliderJoint&>(rig.joints[0]); }

// Величина против точного ответа: строка таблицы и проверка допуска.
void expect(const char* what, double value, double exact, double tolerance) {
    std::printf("  %-66s %11.6f   точно %9.6f ± %g\n", what, value, exact, tolerance);
    CHECK_NEAR(value, exact, tolerance);
}

double tiltOf(Quaternion q) { return 2 * std::hypot(double(q.x), double(q.y), double(q.z)); } // угол малого поворота, рад

void hingeDrive() {
    const Vector3 axis = (1 / kp::sqrt(Real(2))) * Vector3{1, 1, 0};
    Rig free = wheel(axis, 5, std::numeric_limits<Real>::infinity());
    free.run(60);
    expect("привод шарнира, ось (1, 1, 0): скорость вдоль оси, рад/с", double(free.spin[1].dot(axis)), 5, 0.025);
    expect("  вращение поперёк оси, рад/с", double((free.spin[1] - free.spin[1].dot(axis) * axis).length()), 0, 0.025);
    Rig weak = wheel({0, 0, 1}, 100, 0.02);
    weak.run(60);
    expect("привод с пределом момента 0,02 Н·м за 1 с: скорость, рад/с", double(weak.spin[1].z), 0.02 / kInertia, 0.01 * 0.02 / kInertia);
    expect("  угол, рад", weak.coordinate(), 0.02 / (2 * kInertia), 0.01 * 0.02 / (2 * kInertia));
}

// Два свободных куба на общей оси x, привод держит 2 рад/с: b относительно a.
void hingeOfTwo() {
    Rig rig(false);
    const int a = rig.cube({0, 1, 0}), b = rig.cube({0.5, 1, 0});
    HingeJoint& hinge = rig.join<HingeJoint>(a, b, {0.25, 1, 0}, Vector3{1, 0, 0});
    hinge.holdSpeed = true, hinge.driveSpeed = 2;
    rig.run(60);
    expect("шарнир двух свободных тел: скорость b относительно a, рад/с", double(rig.spin[size_t(b)].x - rig.spin[size_t(a)].x), 2, 0.01);
    expect("  сумма вращений (момент импульса пары), рад/с", double(rig.spin[size_t(b)].x + rig.spin[size_t(a)].x), 0, 0.01);
}

void hingeLimits() {
    for (const Real speed : {Real(100), Real(-100)}) {
        Rig rig = wheel({0, 0, 1}, speed, 0.02);
        HingeJoint& hinge = static_cast<HingeJoint&>(rig.joints[0]);
        hinge.lower = -0.2, hinge.upper = 0.3;
        rig.run(180);
        expect(speed > 0 ? "верхний предел шарнира 0,3 рад: угол, рад" : "нижний предел шарнира −0,2 рад: угол, рад", rig.coordinate(), speed > 0 ? 0.3 : -0.2, 0.002);
        expect("  скорость у предела, рад/с", double(rig.spin[1].z), 0, 0.01);
    }
}

void sliderFreedom() {
    Rig fall = slide(true, {0, 1, 0});
    fall.run(30);
    expect("ползун по отвесу без привода за 0,5 с: ход, м", fall.coordinate(), -kGravity * 0.25 / 2, 0.01 * kGravity * 0.25 / 2);
    expect("  уход вбок, м", std::hypot(double(fall.bodies[1].position.x), double(fall.bodies[1].position.z)), 0, 1e-4);
    Rig across = slide(true, {1, 0, 0}, {0, 1, 0.3});
    across.bodies[1].linearMomentum = {8, 0, 0};
    across.run(60);
    expect("ползун поперёк тяжести, 1 м/с за 1 с: ход, м", across.coordinate(), 1, 0.005);
    expect("  высота центра, м", double(across.bodies[1].position.y), 1, 0.003);
    expect("  наклон, рад", tiltOf(across.bodies[1].orientation), 0, 0.01);
}

void sliderDrive() {
    Rig lift = slide(true, {0, 1, 0});
    sliderOf(lift).holdSpeed = true, sliderOf(lift).driveSpeed = 0.5;
    lift.run(60);
    expect("привод ползуна 0,5 м/с против тяжести: скорость, м/с", double(lift.velocity[1].y), 0.5, 0.0025);
    expect("  ход за 1 с, м", lift.coordinate(), 0.5, 0.005);
    Rig weak = slide(false, {1, 0, 0});
    sliderOf(weak).holdSpeed = true, sliderOf(weak).driveSpeed = 100, sliderOf(weak).driveStrength = 100;
    weak.run(30);
    expect("привод ползуна с пределом силы 100 Н за 0,5 с: скорость, м/с", double(weak.velocity[1].x), 100 * 0.5 / 8, 0.01 * 100 * 0.5 / 8);
}

// Два свободных куба на ползуне поперёк линии центров, привод толкает с силой 8 Н: силы пары приложены в одной точке, поэтому
// импульс и момент импульса пары остаются нулевыми, хотя оба тела летят и поворачиваются.
void sliderOfTwo() {
    Rig rig(false);
    const int a = rig.cube({0, 1, 0}), b = rig.cube({0.5, 1, 0});
    SliderJoint& slider = rig.join<SliderJoint>(a, b, {0.5, 1, 0}, Vector3{0, 1, 0});
    slider.holdSpeed = true, slider.driveSpeed = 100, slider.driveStrength = 8;
    rig.run(30);
    Vector3 momentum, turning;
    for (const int i : {a, b}) {
        momentum += 8 * rig.velocity[size_t(i)];
        turning += rig.bodies[size_t(i)].position.cross(8 * rig.velocity[size_t(i)]) + kInertia * rig.spin[size_t(i)];
    }
    CHECK(8 * rig.velocity[size_t(b)].length() > 4, "привод ползуна двух свободных тел не разогнал их: импульс тела b %.4f кг·м/с", 8 * double(rig.velocity[size_t(b)].length()));
    expect("ползун двух свободных тел, 8 Н за 0,5 с: импульс пары, кг·м/с", double(momentum.length()), 0, 0.01);
    expect("  момент импульса пары, кг·м²/с", double(turning.length()), 0, 0.01);
}

void sliderLimits() {
    Rig rig = slide(true, {0, 1, 0});
    sliderOf(rig).lower = -0.06, sliderOf(rig).upper = 0.06;
    rig.run(120);
    expect("пределы ползуна ±0,06 м под тяжестью: ход, м", rig.coordinate(), -0.06, 0.0005);
    expect("  скорость на пределе, м/с", double(rig.velocity[1].y), 0, 0.001);
}

// Жёсткое сочленение, рамки которого заданы врозь: точка тела b сдвинута на 0,1 м, его оси повёрнуты на 0,3 рад.
void framesApart() {
    Rig rig(false);
    FixedJoint& joint = rig.join<FixedJoint>(0, rig.cube({0, 1, 0}), {0, 1, 0});
    joint.anchorB += Vector3{0.1, 0, 0}, joint.frameB = joint.frameB * Quaternion::fromRotationVector({0, 0, 0.3});
    rig.run(60);
    const Body &a = rig.bodies[0], &b = rig.bodies[1];
    expect("рамки врозь на 0,1 м и 0,3 рад: между точками сочленения, м", double((b.pose().point(joint.anchorB) - a.pose().point(joint.anchorA)).length()), 0, 0.001);
    expect("  между осями рамок, рад", tiltOf((a.orientation * joint.frameA).conjugate() * (b.orientation * joint.frameB)), 0, 0.002);
}

// Привод включают, выключают и разворачивают на ходу; в сцене при создании приводов нет.
void driveOnTheRun() {
    Rig rig(false);
    rig.join<HingeJoint>(0, rig.cube({0, 1, 0}), {0, 1, 0}, Vector3{0, 0, 1});
    CubeSystem cubes(rig.bodies, rig.settings, rig.joints);
    const auto after = [&](bool hold, float speed) {
        cubes.setDrive(0, hold, speed, std::numeric_limits<float>::infinity());
        for (int frame = 0; frame < 30; ++frame) cubes.step(1.0f / 60);
        return rig.read(cubes), double(rig.spin[1].z);
    };
    expect("привод на ходу: включён на 5 рад/с", after(true, 5), 5, 0.025);
    expect("  выключен — скорость остаётся", after(false, 0), 5, 0.025);
    expect("  включён обратный, −2 рад/с", after(true, -2), -2, 0.01);
    Rig loaded = wheel({0, 0, 1}, 100, 0.02);
    CubeSystem pushed(loaded.bodies, loaded.settings, loaded.joints);
    for (int frame = 0; frame < 60; ++frame) {
        if (frame == 30) pushed.setDrive(0, false, 0, 0);
        pushed.step(1.0f / 60);
    }
    loaded.read(pushed);
    expect("  выключен под нагрузкой через 0,5 с — больше не разгоняет, рад/с", double(loaded.spin[1].z), 0.02 * 0.5 / kInertia, 0.01 * 0.02 * 0.5 / kInertia);
}

// Сочленения и контакты вместе: моторные колёса толкают кузов трением о пол.
void carDrives() {
    gpu::scenes::Scene scene;
    gpu::scenes::addCar(scene, gpu::scenes::Wheels{}, {0, 0, 0}, 1);
    scene.bodies.push_back(Body::box({20, 0.25, 2}, 0, {0, -0.25, 0}));
    scene.settings.substeps = 8, scene.settings.contactHertz = 60, scene.settings.staticHertz = 120;
    CubeSystem cubes(scene.bodies, scene.settings, scene.joints);
    const auto chassisAfter = [&](int frames) {
        for (int frame = 0; frame < frames; ++frame) cubes.step(1.0f / 60);
        return cubes.states()[0];
    };
    const CubeSystem::State start = chassisAfter(60), end = chassisAfter(60);
    expect("машинка на четырёх моторных колёсах, 1 м/с: скорость кузова, м/с", double(end.position[0] - start.position[0]), 0.9971, 0.02);
    expect("  высота кузова, м", double(end.position[1]), 0.25, 0.005);
    expect("  увод вбок за секунду, м", double(end.position[2] - start.position[2]), 0, 0.005);
}

template <class Scene> bool refused(Scene scene) {
    Rig rig(false);
    scene(rig);
    try {
        CubeSystem cubes(rig.bodies, rig.settings, rig.joints);
    } catch (const std::runtime_error&) {
        return true;
    }
    return false;
}

void refusals() {
    CHECK(refused([](Rig& rig) { rig.join<HingeJoint>(0, rig.cube({0, 1, 0}), {0, 1, 0}, Vector3{1, 0, 0}).stiffness = 10; }), "пружина сочленения принята без отказа");
    CHECK(refused([](Rig& rig) { rig.join<HingeJoint>(0, rig.cube({0, 1, 0}), {0, 1, 0}, Vector3{1, 0, 0}).holdPosition = true; }), "мотор положения принят без отказа");
    CHECK(refused([](Rig& rig) { rig.joints.add(DistanceJoint(0, rig.bodies[0], rig.cube({0, 1, 0}), rig.bodies[1], {0, 2, 0}, {0, 1, 0})); }), "тяга принята без отказа");
}

} // namespace

int main() {
    hingeDrive(), hingeOfTwo(), hingeLimits(), sliderFreedom(), sliderDrive(), sliderOfTwo(), sliderLimits(), framesApart(), driveOnTheRun(), carDrives(), refusals();
    std::printf("сочленения массового режима: проверок %d, отказов %d\n", kp::test::checks, kp::test::failures);
    return kp::test::failures;
}
