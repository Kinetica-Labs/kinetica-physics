// gpu-bodies — правки тел массового режима между шагами (CubeBodies) против точных ответов, на том устройстве, что выбрано
// запуском (карта или KP_DEVICE=cpu): внешние сила и момент на один шаг, импульс, запись скорости и позы, ведомые тела
// (без массы, со скоростью извне). Куб с ребром 0,2 м: масса m = 8 кг, момент инерции I = 0,05333 кг·м². Кадр 1/60 с,
// 4 подшага (h = 1/240 с). Допуски записаны до прогона:
//   сила 16 Н в центре, 1 с: v = F t / m = 2 м/с — 0,1 %; путь F t² / 2m = 1 м — 1 % (неявный шаг даёт +h / t = 0,4 %);
//     вращения нет — 10⁻⁴ рад/с; сила, приложенная один раз, действует один шаг: v = F dt / m — 0,1 %;
//   сила 1 Н в точке на 0,1 м от центра, 0,5 с: ω = (r × F) t / I = −0,9375 рад/с и v = F t / m — 0,5 %;
//   момент 0,04 Н·м по мировой оси y на брусок 0,1 × 0,2 × 0,4 м, повёрнутый на 90° (его ось x смотрит по y):
//     ω = τ t / I_x = 0,3 рад/с — 0,5 % (с инерцией не той оси было бы 0,353);
//   висение: сила m g вверх при тяжести, 2 с — уход меньше 0,1 мм, скорость меньше 10⁻⁴ м/с; тяга 1,1 m g, 1 с:
//     v = 0,1 g t — 0,1 %, высота 0,1 g t² / 2 — 1 %;
//   сила на лежащий куб (трение 0,6): 20 Н < μ m g = 47,1 Н — стоит: скорость меньше 5 мм/с, уход меньше 1 мм; 60 Н, 1 с:
//     v = (F − μ m g) t / m = 1,614 м/с — 2 %;
//   импульс 8 Н·с в центре: v = 1 м/с сразу, до шага, — 10⁻⁶; импульс 0,8 Н·с в точке на 0,1 м от центра: Δω = −1,5 рад/с —
//     10⁻⁵; угловой импульс 0,016: Δω = 0,3 рад/с — 10⁻⁵; телу без массы импульс ничего не меняет;
//   запись скорости: читается та же — 10⁻⁶; через секунду тело прошло v t — 10⁻⁴ м;
//   запись позы: читается та же — 10⁻⁶; куб, перенесённый на метр над полом до первого кадра, ложится там же, где куб,
//     поставленный туда сразу, — 10⁻⁶ м (запись позы следов не оставляет); перенесённый после покоя падает и ложится:
//     высота 0,1 м — 3 мм, место — 20 мм (до прогона стояло 1 мм — не выдержано: посадка плашмя с 0,9 м сама уводит куб на
//     12 мм, с переносом и без него; запись в данных landing_skid); пол, опущенный на 0,5 м: куб ложится на новом месте — 3 мм;
//   ведомое тело со скоростью 0,5 м/с и вращением 1 рад/с, 2 с при тяжести: путь v t — 10⁻⁴ м, высота прежняя — 10⁻⁶ м,
//     угол ω t — 10⁻⁴ рад, скорость та же — 10⁻⁷; тело без массы, заданное сразу со скоростью (drivenVelocity), идёт так же;
//   ведомая площадка идёт вверх 0,2 м/с с кубом на ней, 2 с: куб стоит на площадке — 2 мм, его скорость 0,2 м/с — 1 %;
//   площадка идёт вбок 0,5 м/с, трение 0,6: куб разгоняется трением и едет с ней — 1 %, отстав на v² / 2μg = 21,2 мм — 5 мм;
//   та же площадка 4 × 4 м с сотней кубов (все пары сходятся на одном ведомом теле): у каждого куба тот же закон —
//     скорость самого медленного 0,5 м/с — 1 %, наименьшее и наибольшее отставание 21,2 мм — 5 мм;
//   ведомый толкатель 0,3 м/с толкает куб по полу, 3 с: скорость куба 0,3 м/с — 2 %, куб вплотную к толкателю — 3 мм;
//   ведомая площадка без скорости под упавшим кубом стоит на месте точно; куб лежит на ней — 2 мм;
//   привод в позу (leadTo) за кадр: место — 10⁻⁵ м; поворот на 0,4 рад за кадр (24 рад/с) — 10⁻³ рад (поворот тела на
//     подшаге — первого порядка: расчётная ошибка 4 (0,1 − 2 arctg 0,05) = 3,3·10⁻⁴ рад); следующий привод ведёт от места,
//     где тело оказалось, и ошибка не копится: после него — 10⁻⁵ рад;
//   чего режим не умеет — отказ со словами: скорость неподвижному телу, привод в позу телу с массой, ведомое тело с
//     массой, ведомые тела при жёстком решении островов.
// Код выхода — число отказов.

#include "CubeBodies.h"
#include "CubeSystem.h"
#include "../../tests/Check.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <vector>

using namespace kp;
using kp::gpu::CubeBodies;
using kp::gpu::CubeSystem;

namespace {

constexpr double kMass = 8, kInertia = 8 * (0.04 + 0.04) / 12, kGravity = 9.81, kFriction = 0.6;

Vector3 vectorOf(const float v[3]) { return {v[0], v[1], v[2]}; }
Quaternion turnOf(const float q[4]) { return {q[0], q[1], q[2], q[3]}; }
double angleBetween(Quaternion a, Quaternion b) { // угол поворота от a к b, рад
    const Quaternion d = b * a.conjugate();
    return 2 * std::atan2(std::hypot(double(d.x), double(d.y), double(d.z)), std::fabs(double(d.w)));
}

// Сцена: тела движка, из них ведомые (led); после start() — система и её тела.
struct Rig {
    std::vector<Body> bodies;
    std::vector<int> led;
    CubeSystem::Settings settings;
    std::unique_ptr<CubeSystem> cubes;

    explicit Rig(bool gravity) { settings.gravity[1] = gravity ? -float(kGravity) : 0; }
    int add(Body body) { return body.friction = kFriction, bodies.push_back(body), int(bodies.size()) - 1; }
    int cube(Vector3 at) { return add(Body::box({0.1, 0.1, 0.1}, 1000, at)); }
    int floor() { return add(Body::box({5, 0.5, 5}, 0, {0, -0.5, 0})); } // верх пола — y = 0
    int ledBox(Vector3 half, Vector3 at) { return led.push_back(add(Body::box(half, 0, at))), led.back(); }
    CubeBodies& start() { return cubes = std::make_unique<CubeSystem>(bodies, settings, JointSet{}, led), cubes->bodies(); }
    void run(int frames, const std::function<void()>& before = nullptr) {
        for (int frame = 0; frame < frames; ++frame) {
            if (before) before();
            cubes->step(1.0f / 60);
        }
    }
    Vector3 position(int body) const { return vectorOf(cubes->bodies().states()[size_t(body)].position); }
    Vector3 velocity(int body) const { return vectorOf(cubes->bodies().states()[size_t(body)].velocity); }
    Vector3 spin(int body) const { return vectorOf(cubes->bodies().states()[size_t(body)].spin); }
    Quaternion orientation(int body) const { return turnOf(cubes->bodies().states()[size_t(body)].orientation); }
};

void expect(const char* what, double value, double exact, double tolerance) {
    std::printf("  %-74s %12.7f   точно %10.7f ± %g\n", what, value, exact, tolerance);
    CHECK_NEAR(value, exact, tolerance);
}

void forceAtCentre() {
    Rig rig(false);
    const int cube = rig.cube({0, 1, 0});
    CubeBodies& bodies = rig.start();
    rig.run(60, [&] { bodies.applyForce(cube, {{16, 0, 0}, {}}); });
    expect("сила 16 Н в центре, 1 с: скорость, м/с", double(rig.velocity(cube).x), 16 / kMass, 0.002);
    expect("  путь, м", double(rig.position(cube).x), 16 / (2 * kMass), 0.01);
    expect("  вращение, рад/с", double(rig.spin(cube).length()), 0, 1e-4);

    Rig once(false);
    const int pushed = once.cube({0, 1, 0});
    once.start().applyForce(pushed, {{16, 0, 0}, {}});
    once.run(60);
    expect("сила, приложенная один раз, действует один шаг: скорость, м/с", double(once.velocity(pushed).x), 16 / 60.0 / kMass, 16 / 60.0 / kMass * 1e-3);
}

void forceAtPoint() {
    Rig rig(false);
    const int cube = rig.cube({0, 1, 0});
    CubeBodies& bodies = rig.start();
    rig.run(30, [&] { bodies.applyForce(cube, bodies.wrenchAt(cube, {0, 0, 1}, rig.position(cube) + Vector3{0.1, 0, 0})); });
    expect("сила 1 Н в точке на 0,1 м от центра, 0,5 с: вращение, рад/с", double(rig.spin(cube).y), -0.1 * 0.5 / kInertia, 0.005 * 0.1 * 0.5 / kInertia);
    expect("  скорость, м/с", double(rig.velocity(cube).z), 0.5 / kMass, 0.005 * 0.5 / kMass);
}

// Брусок 0,1 × 0,2 × 0,4 м: I_x = m (0,2² + 0,4²) / 12. Повёрнут на 90° вокруг z — его ось x смотрит по мировой y.
void torqueOnBrick() {
    Rig rig(false);
    Body brick = Body::box({0.05, 0.1, 0.2}, 1000, {0, 1, 0});
    brick.orientation = Quaternion::fromRotationVector({0, 0, kPi / 2});
    const int body = rig.add(brick);
    CubeBodies& bodies = rig.start();
    rig.run(60, [&] { bodies.applyForce(body, {{}, {0, 0.04, 0}}); });
    const double exact = 0.04 / (kMass * (0.04 + 0.16) / 12);
    expect("момент 0,04 Н·м по оси x повёрнутого бруска, 1 с: вращение, рад/с", double(rig.spin(body).y), exact, 0.005 * exact);
}

void hover() {
    Rig rig(true);
    const int cube = rig.cube({0, 1, 0});
    CubeBodies& bodies = rig.start();
    rig.run(120, [&] { bodies.applyForce(cube, {{0, kMass * kGravity, 0}, {}}); });
    expect("висение (сила m g вверх), 2 с: уход, м", double(rig.position(cube).y) - 1, 0, 1e-4);
    expect("  скорость, м/с", double(rig.velocity(cube).length()), 0, 1e-4);

    Rig climb(true);
    const int lifted = climb.cube({0, 1, 0});
    CubeBodies& climbing = climb.start();
    climb.run(60, [&] { climbing.applyForce(lifted, {{0, 1.1 * kMass * kGravity, 0}, {}}); });
    expect("тяга 1,1 m g, 1 с: скорость, м/с", double(climb.velocity(lifted).y), 0.1 * kGravity, 1e-3 * 0.1 * kGravity);
    expect("  высота, м", double(climb.position(lifted).y) - 1, 0.05 * kGravity, 0.01 * 0.05 * kGravity);
}

void forceOnResting() {
    for (const double force : {20.0, 60.0}) {
        Rig rig(true);
        rig.floor();
        const int cube = rig.cube({0, 0.1, 0});
        CubeBodies& bodies = rig.start();
        rig.run(60); // куб лёг
        const double before = double(rig.position(cube).x);
        rig.run(60, [&] { bodies.applyForce(cube, {{force, 0, 0}, {}}); });
        if (force < kFriction * kMass * kGravity) {
            expect("сила 20 Н на лежащий куб (меньше трения 47,1 Н), 1 с: скорость, м/с", double(rig.velocity(cube).x), 0, 0.005);
            expect("  уход, м", double(rig.position(cube).x) - before, 0, 0.001);
        } else {
            const double exact = (force - kFriction * kMass * kGravity) / kMass;
            expect("сила 60 Н на лежащий куб, 1 с: скорость, м/с", double(rig.velocity(cube).x), exact, 0.02 * exact);
        }
    }
}

void impulses() {
    Rig rig(false);
    const int ground = rig.floor(), cube = rig.cube({0, 1, 0});
    CubeBodies& bodies = rig.start();
    bodies.applyImpulse(cube, {{8, 0, 0}, {}});
    expect("импульс 8 Н·с в центре: скорость сразу, м/с", double(rig.velocity(cube).x), 1, 1e-6);
    bodies.applyImpulse(cube, bodies.wrenchAt(cube, {0, 0, 0.8}, rig.position(cube) + Vector3{0.1, 0, 0}));
    expect("импульс 0,8 Н·с в точке на 0,1 м от центра: вращение, рад/с", double(rig.spin(cube).y), -0.08 / kInertia, 1e-5);
    expect("  скорость, м/с", double(rig.velocity(cube).z), 0.1, 1e-6);
    bodies.applyImpulse(cube, {{}, {0.016, 0, 0}});
    expect("угловой импульс 0,016 кг·м²/с: вращение, рад/с", double(rig.spin(cube).x), 0.016 / kInertia, 1e-5);
    bodies.applyImpulse(ground, {{8, 0, 0}, {0, 1, 0}}), bodies.applyForce(ground, {{8, 0, 0}, {0, 1, 0}});
    rig.run(30);
    expect("через 0,5 с после импульса: путь, м", double(rig.position(cube).x), 0.5, 5e-4);
    expect("импульс и сила телу без массы: его скорость, м/с", double(rig.velocity(ground).length() + rig.spin(ground).length()), 0, 0);
}

void stateWrites() {
    Rig rig(false);
    const int cube = rig.cube({0, 1, 0});
    CubeBodies& bodies = rig.start();
    bodies.setVelocity(cube, {1, 2, 3}, {0.1, 0.2, 0.3});
    expect("запись скорости: читается та же, м/с", double((rig.velocity(cube) - Vector3{1, 2, 3}).length()), 0, 1e-6);
    expect("  и вращение, рад/с", double((rig.spin(cube) - Vector3{0.1, 0.2, 0.3}).length()), 0, 1e-6);
    rig.run(60);
    expect("  через секунду тело прошло v t: ошибка, м", double((rig.position(cube) - Vector3{1, 3, 3}).length()), 0, 1e-4);

    Rig moved(true);
    const int ground = moved.floor(), resting = moved.cube({0, 0.1, 0});
    CubeBodies& onFloor = moved.start();
    moved.run(30);
    onFloor.setPose(resting, {2, 1, 0}, {});
    expect("запись позы: читается та же, м", double((moved.position(resting) - Vector3{2, 1, 0}).length()), 0, 1e-6);
    moved.run(120);
    expect("  куб, перенесённый на метр над полом, лёг: высота, м", double(moved.position(resting).y), 0.1, 0.003);
    expect("  место, м", double(moved.position(resting).x), 2, 0.02);
    onFloor.setPose(ground, {0, -1, 0}, {});
    moved.run(120);
    expect("  пол опущен на 0,5 м: куб лёг на новом месте, высота, м", double(moved.position(resting).y), -0.4, 0.003);

    const auto landed = [](bool carried) { // где лёг куб, упавший с (2, 1, 0): перенесённый туда до первого кадра или поставленный сразу
        Rig rig(true);
        rig.floor();
        const int cube = rig.cube(carried ? Vector3{0, 0.1, 0} : Vector3{2, 1, 0});
        CubeBodies& bodies = rig.start();
        if (carried) bodies.setPose(cube, {2, 1, 0}, {});
        rig.run(120);
        return rig.position(cube);
    };
    expect("  перенесённый до первого кадра лёг там же, где поставленный сразу: расхождение, м", double((landed(true) - landed(false)).length()), 0, 1e-6);
}

void ledMotion() {
    Rig rig(true);
    rig.cube({5, 5, 5}); // подвижное тело сцене обязательно
    const int led = rig.ledBox({0.1, 0.1, 0.1}, {0, 3, 0});
    Body driven = Body::box({0.1, 0.1, 0.1}, 0, {0, 6, 0});
    driven.drivenVelocity = {0.5, 0, 0};
    const int given = rig.add(driven);
    rig.start().setVelocity(led, {0.5, 0, 0}, {0, 1, 0});
    rig.run(120);
    expect("ведомое тело 0,5 м/с и 1 рад/с, 2 с при тяжести: путь, м", double(rig.position(led).x), 1, 1e-4);
    expect("  высота, м", double(rig.position(led).y), 3, 1e-6);
    expect("  угол, рад", angleBetween({}, rig.orientation(led)), 2, 1e-4);
    expect("  скорость та же, м/с", double((rig.velocity(led) - Vector3{0.5, 0, 0}).length() + (rig.spin(led) - Vector3{0, 1, 0}).length()), 0, 1e-7);
    expect("тело без массы со скоростью, заданной в сцене, 2 с: путь, м", double(rig.position(given).x), 1, 1e-4);
}

// Куб на ведомой площадке: верх площадки — y = 1, куб стоит на ней.
struct Platform {
    Rig rig{true};
    int platform = rig.ledBox({0.5, 0.05, 0.5}, {0, 0.95, 0}), cube;
    explicit Platform(double cubeHeight) : cube(rig.cube({0, cubeHeight, 0})) {}
};

void ledCarries() {
    Platform up(1.1);
    up.rig.start().setVelocity(up.platform, {0, 0.2, 0}, {});
    up.rig.run(120);
    expect("площадка идёт вверх 0,2 м/с, 2 с: её высота, м", double(up.rig.position(up.platform).y), 1.35, 1e-4);
    expect("  куб стоит на ней: высота над площадкой, м", double(up.rig.position(up.cube).y - up.rig.position(up.platform).y), 0.15, 0.002);
    expect("  скорость куба, м/с", double(up.rig.velocity(up.cube).y), 0.2, 0.002);

    Platform aside(1.1);
    aside.rig.start().setVelocity(aside.platform, {0.5, 0, 0}, {});
    aside.rig.run(120);
    expect("площадка идёт вбок 0,5 м/с, трение 0,6, 2 с: скорость куба, м/с", double(aside.rig.velocity(aside.cube).x), 0.5, 0.005);
    expect("  куб отстал на v² / 2μg, м", double(aside.rig.position(aside.platform).x - aside.rig.position(aside.cube).x), 0.25 / (2 * kFriction * kGravity), 0.005);

    Platform still(1.6);
    still.rig.start();
    const Vector3 stood = still.rig.position(still.platform);
    still.rig.run(120);
    expect("ведомая площадка без скорости под упавшим кубом: её уход, м", double((still.rig.position(still.platform) - stood).length()), 0, 0);
    expect("  куб лежит на ней: высота, м", double(still.rig.position(still.cube).y), 1.1, 0.002);
}

// Сто кубов на одной ведомой площадке: пары всех кубов сходятся на одном теле.
void ledCarriesMany() {
    Rig rig(true);
    const int deck = rig.ledBox({2, 0.05, 2}, {0, 0.95, 0});
    const auto place = [](int k) { return Vector3{0.3 * (k % 10) - 1.35, 1.1, 0.3 * (k / 10) - 1.35}; };
    std::vector<int> riders;
    for (int k = 0; k < 100; ++k) riders.push_back(rig.cube(place(k)));
    rig.start().setVelocity(deck, {0.5, 0, 0}, {});
    rig.run(120);
    double slowest = 1e9, least = 1e9, most = -1e9;
    for (int k = 0; k < 100; ++k) {
        const double lag = double(rig.position(deck).x - rig.position(riders[size_t(k)]).x + place(k).x);
        slowest = std::min(slowest, double(rig.velocity(riders[size_t(k)]).x)), least = std::min(least, lag), most = std::max(most, lag);
    }
    expect("площадка идёт вбок 0,5 м/с с сотней кубов, 2 с: скорость самого медленного, м/с", slowest, 0.5, 0.005);
    expect("  наименьшее отставание, м", least, 0.25 / (2 * kFriction * kGravity), 0.005);
    expect("  наибольшее отставание, м", most, 0.25 / (2 * kFriction * kGravity), 0.005);
}

void ledPushes() {
    Rig rig(true);
    rig.floor();
    const int cube = rig.cube({0.5, 0.1, 0}), pusher = rig.ledBox({0.1, 0.1, 0.1}, {0, 0.11, 0});
    rig.start().setVelocity(pusher, {0.3, 0, 0}, {});
    rig.run(180);
    expect("ведомый толкатель 0,3 м/с толкает куб по полу, 3 с: скорость куба, м/с", double(rig.velocity(cube).x), 0.3, 0.006);
    expect("  куб вплотную к толкателю: расстояние центров, м", double(rig.position(cube).x - rig.position(pusher).x), 0.2, 0.003);
}

void leadToPose() {
    Rig rig(true);
    rig.cube({5, 5, 5});
    const int led = rig.ledBox({0.1, 0.1, 0.1}, {0, 1, 0});
    CubeBodies& bodies = rig.start();
    const Quaternion turned = Quaternion::fromRotationVector({0, 0, 0.4});
    bodies.leadTo(led, {0.3, 1.2, -0.1}, turned, 1.0 / 60);
    expect("привод в позу за кадр: скорость, м/с", double((rig.velocity(led) - Vector3{18, 12, -6}).length()), 0, 1e-4);
    rig.run(1);
    expect("  место после кадра: ошибка, м", double((rig.position(led) - Vector3{0.3, 1.2, -0.1}).length()), 0, 1e-5);
    expect("  поворот на 0,4 рад за кадр: ошибка, рад", angleBetween(turned, rig.orientation(led)), 0, 1e-3);
    const Quaternion further = Quaternion::fromRotationVector({0, 0, 0.41});
    bodies.leadTo(led, {0.3, 1.2, -0.1}, further, 1.0 / 60);
    rig.run(1);
    expect("  следующий привод ведёт от места, где тело оказалось: ошибка, рад", angleBetween(further, rig.orientation(led)), 0, 1e-5);
}

template <class Attempt> bool refused(Attempt attempt) {
    try {
        attempt();
    } catch (const std::runtime_error&) {
        return true;
    }
    return false;
}

void refusals() {
    Rig rig(true);
    const int ground = rig.floor(), cube = rig.cube({0, 0.1, 0});
    CubeBodies& bodies = rig.start();
    CHECK(refused([&] { bodies.setVelocity(ground, {1, 0, 0}, {}); }), "скорость неподвижному телу принята без отказа");
    CHECK(refused([&] { bodies.leadTo(cube, {0, 1, 0}, {}, 1.0 / 60); }), "привод в позу телу с массой принят без отказа");
    CHECK(refused([] {
        Rig massive(true);
        massive.led.push_back(massive.cube({0, 1, 0}));
        massive.start();
    }), "ведомое тело с массой принято без отказа");
    CHECK(refused([] {
        Rig rigid(true);
        rigid.cube({0, 1, 0}), rigid.ledBox({0.1, 0.1, 0.1}, {0, 3, 0});
        rigid.settings.rigidPairs = 32;
        rigid.start();
    }), "ведомые тела при жёстком решении островов приняты без отказа");
}

} // namespace

int main() {
    forceAtCentre(), forceAtPoint(), torqueOnBrick(), hover(), forceOnResting(), impulses(), stateWrites(), ledMotion(), ledCarries(), ledCarriesMany(), ledPushes(), leadToPose(), refusals();
    std::printf("тела массового режима: проверок %d, отказов %d\n", kp::test::checks, kp::test::failures);
    return kp::test::failures;
}
