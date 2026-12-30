// Силы извне: приложенная сила и момент, взрыв и толчок, тела, которые движутся по заданию.
#include "Check.hpp"
#include "TestWorld.hpp"

#include "world/AreaImpulse.hpp"
#include "world/DebugGeometry.hpp"

#include <algorithm>
#include <cmath>

namespace {
using namespace kp;
using namespace kp::test;

// Угол поворота тела от единичной ориентации, рад.
double turnOf(const Body& body) {
    const Quaternion& q = body.orientation;
    return 2 * std::atan2(std::sqrt(double(q.x * q.x + q.y * q.y + q.z * q.z)), std::fabs(double(q.w)));
}

// Свободный шар без тяжести под силой F и моментом τ, приложенными перед каждым шагом:
// p = F t, L = τ t, x = F t² / 2m, угол = τ t² / 2I. Допуск пути и угла path — относительный.
// Основной шаг держит скорости во float: 480 подшагов копят до 480 · 6e-8 = 3e-5 округления, допуск 1e-5.
void forceMovesFreeBody(StepMethod method, double path) {
    World world = weightless(method);
    const BodyId id = world.addBody(Body::sphere(0.2, 1000));
    const Vector3 force{3, -1, 2}, torque{0, 0.5, 0};
    for (int k = 0; k < 60; ++k) {
        applyForce(world.body(id), force, world.body(id).position), applyTorque(world.body(id), torque);
        world.step(kFrame);
    }
    const Body& body = world.body(id);
    const double mass = massOf(body), inertia = 1 / double(body.mass.inverseInertia.y);
    const double momentum = double((body.linearMomentum - force).length()) / double(force.length()),
                 spin = double((body.angularMomentum - torque).length()) / double(torque.length());
    const double rounding = isExact(method) ? 1e-12 : 1e-5;
    CHECK(momentum < rounding, "%s шаг: импульс под силой отличается от F t на долю %.2e", nameOf(method), momentum);
    CHECK(spin < rounding, "%s шаг: момент импульса под моментом отличается от τ t на долю %.2e", nameOf(method), spin);
    const double travelled = double((body.position - (Real(0.5) / Real(mass)) * force).length()) /
                             (0.5 * double(force.length()) / mass);
    CHECK(travelled < path, "%s шаг: путь под силой отличается от F t² / 2m на долю %.2e (допуск %.0e)", nameOf(method),
          travelled, path);
    const double angle = 0.5 * double(torque.y) / inertia, turned = std::fabs(turnOf(body) - angle) / angle;
    CHECK(turned < path, "%s шаг: поворот под моментом %.6f рад вместо %.6f (допуск %.0e)", nameOf(method),
          turnOf(body), angle, path);
}

// Сила действует один шаг: после шага она ноль, и следующий шаг импульсов не меняет.
void forceLastsOneStep(StepMethod method) {
    World world = weightless(method);
    const BodyId id = world.addBody(Body::box({0.1, 0.1, 0.1}, 1000, {1, 2, 3}));
    applyForce(world.body(id), {0, 0, 4}, {1.5, 2, 3}); // плечо (0,5; 0; 0): момент r × F = (0; −2; 0)
    CHECK(double((world.body(id).force - Vector3{0, 0, 4}).length()) < 1e-12 &&
              double((world.body(id).torque - Vector3{0, -2, 0}).length()) < 1e-12,
          "сила в точке: момент (%.3f; %.3f; %.3f) вместо (0; −2; 0)", double(world.body(id).torque.x),
          double(world.body(id).torque.y), double(world.body(id).torque.z));
    world.step(kFrame);
    const Body after = world.body(id);
    CHECK(!isForced(after), "%s шаг: сила осталась после шага", nameOf(method));
    const double rounding = isExact(method) ? 1e-12 : 1e-6;
    CHECK(double((after.linearMomentum - Real(1.0 / 60) * Vector3{0, 0, 4}).length()) < rounding * 4 / 60 &&
              double((after.angularMomentum - Real(1.0 / 60) * Vector3{0, -2, 0}).length()) < rounding * 2 / 60,
          "%s шаг: за шаг под силой в точке импульс или момент импульса не F t и не (r × F) t", nameOf(method));
    world.step(kFrame);
    const Body& later = world.body(id);
    const bool same = later.linearMomentum.x == after.linearMomentum.x &&
                      later.linearMomentum.y == after.linearMomentum.y &&
                      later.linearMomentum.z == after.linearMomentum.z &&
                      later.angularMomentum.x == after.angularMomentum.x &&
                      later.angularMomentum.y == after.angularMomentum.y &&
                      later.angularMomentum.z == after.angularMomentum.z;
    CHECK(same, "%s шаг: шаг без силы изменил импульсы: Δp = %.2e, ΔL = %.2e", nameOf(method),
          double((later.linearMomentum - after.linearMomentum).length()),
          double((later.angularMomentum - after.angularMomentum).length()));
}

// Сила −m g держит тело на месте.
void forceBalancesWeight(StepMethod method) {
    World world = worldOf(method);
    const BodyId id = world.addBody(Body::box({0.1, 0.2, 0.3}, 700, {0, 1, 0}));
    for (int k = 0; k < 60; ++k) {
        world.body(id).force = (-1 / world.body(id).mass.inverseMass) * world.gravity;
        world.step(kFrame);
    }
    const double drift = double((world.body(id).position - Vector3{0, 1, 0}).length());
    CHECK(drift < 1e-9, "%s шаг: тело под силой −m g ушло на %.2e м", nameOf(method), drift);
}

// Шар из покоя под силой, которая за кадр унесла бы его на 2 м, и стенка в 0,89 м: поиск пар обязан
// видеть стенку, хотя скорость шара в начале шага — ноль. depth — допустимый вход в стенку, м.
void forcedBodyMeetsWall(StepMethod method, double depth) {
    World world = weightless(method);
    world.addBody(Body::box({0.01, 1, 1}, 0, {1, 0, 0}));
    const BodyId ball = world.addBody(Body::sphere(0.1, 1000));
    world.body(ball).force = {14400 / world.body(ball).mass.inverseMass, 0, 0};
    world.step(kFrame);
    const double front = double(world.body(ball).position.x) + 0.1;
    CHECK(front < 0.99 + depth,
          "%s шаг: шар под силой вошёл в стенку: передняя точка x = %.6f м при стенке от 0,99 (допуск %.0e)",
          nameOf(method), front, depth);
    CHECK(front > 0.98, "%s шаг: шар под силой не дошёл до стенки: x = %.4f м", nameOf(method), front);
}

// Пол и уснувший на нём куб 40 см — тело 1.
World withSleepingCube() {
    World world;
    world.sleeping = true;
    world.addBody(slab());
    world.addBody(Body::box({0.2, 0.2, 0.2}, 1000, {0, 0.2, 0}));
    run(world, 60);
    CHECK(world.report().asleep == 1, "куб на полу не уснул");
    return world;
}

// Сила будит спящий остров на том же шаге.
void forceWakes() {
    World world = withSleepingCube();
    const BodyId cube{1};
    const Real mass = 1 / world.mass(cube).inverseMass;
    for (int step = 0; step < 10; ++step) {
        world.body(cube).force = {20 * mass, 0, 0}; // 20 м/с² при трении μ g = 4,9
        world.step(kFrame);
        if (step == 0) CHECK(world.report().asleep == 0, "сила не разбудила куб");
    }
    CHECK(double(world.body(cube).position.x) > 0.1, "куб под силой сдвинулся всего на %.4f м",
          double(world.body(cube).position.x));
}

// Тень формы: шар — π r²; капсула сбоку — 2 r L + π r², с торца — π r²; брусок — ½ Σ |n · d| по граням, вдоль
// главной диагонали куба со стороной 1 м это √3; цилиндр с торца — π r², где круг заменён многоугольником.
void shadowsHaveTheirArea() {
    const double pi = double(kPi);
    const auto areaOf = [](const Body& body, Vector3 direction) {
        return double(body.shape->shadowArea((1 / direction.length()) * direction));
    };
    const Body ball = Body::sphere(0.2, 1000);
    const Body capsule = Body::capsule(0.5, 0.1, 1000);
    const Body cube = Body::box({0.5, 0.5, 0.5}, 1000);
    const Body plank = Body::box({1, 0.1, 0.25}, 1000);
    CHECK_NEAR(areaOf(ball, {1, 2, 3}), pi * 0.04, 1e-12);
    CHECK_NEAR(areaOf(cube, {0, 0, 1}), 1, 1e-12);
    CHECK_NEAR(areaOf(cube, {1, 1, 1}), std::sqrt(3.0), 1e-12);
    CHECK_NEAR(areaOf(plank, {0, 1, 0}), 1, 1e-12);
    CHECK_NEAR(areaOf(plank, {1, 0, 0}), 0.1, 1e-12);
    const double side = std::max({areaOf(capsule, {1, 0, 0}), areaOf(capsule, {0, 1, 0}), areaOf(capsule, {0, 0, 1})});
    const double end = std::min({areaOf(capsule, {1, 0, 0}), areaOf(capsule, {0, 1, 0}), areaOf(capsule, {0, 0, 1})});
    CHECK_NEAR(side, 2 * 0.1 * 1 + pi * 0.01, 1e-12);
    CHECK_NEAR(end, pi * 0.01, 1e-12);
    const Body drum = Body::cylinder(0.05, 0.2, 1000);
    const double top = std::max({areaOf(drum, {1, 0, 0}), areaOf(drum, {0, 1, 0}), areaOf(drum, {0, 0, 1})});
    CHECK_NEAR(top / (pi * 0.04), 1, 0.007);
}

// Взрыв 10 Н·с/м²: шар на оси получает импульс вдоль неё — 10 π r² с линейным спадом (ближайшая точка в 0,9 м от
// центра, доля 1 − 0,9/2); тело за радиусом действия и неподвижное тело не меняются.
void explosionPushesAlongItsRay() {
    World world;
    const BodyId near = world.addBody(Body::sphere(0.1, 1000, {1, 0, 0})),
                 far = world.addBody(Body::sphere(0.1, 1000, {3, 0, 0}));
    world.addBody(Body::box({0.1, 0.1, 0.1}, 0, {0, 1, 0}));
    CHECK(applyExplosionForce(world, {}, 2, 10) == 1, "взрыв задел не одно тело");
    const Vector3 momentum = world.body(near).linearMomentum;
    CHECK_NEAR(double(momentum.x), 5.5 * double(kPi) * 0.01, 1e-9);
    CHECK(double((momentum - Vector3{momentum.x, 0, 0}).length()) < 1e-9, "импульс шара не вдоль оси");
    CHECK(double(world.body(near).angularMomentum.length()) < 1e-12, "взрыв закрутил шар на оси");
    CHECK(double(world.body(far).linearMomentum.length()) == 0, "взрыв задел тело за радиусом действия");
    // Толчок в направлении со спадом степени 2: доля (1 − 0,9/2)², в центре масс, без закрутки.
    world.body(near).linearMomentum = {};
    CHECK(applyDirectedImpulse(world, {}, 2, {0, 3, 0}, 2) == 1, "толчок задел не одно тело");
    CHECK_NEAR(double(world.body(near).linearMomentum.y), 0.9075, 1e-9);
    CHECK(double(world.body(near).angularMomentum.length()) == 0, "толчок в центр масс закрутил тело");
}

// Взрыв 4 Н·с/м² сбоку от куба со стороной 1 м: тень 1 м², импульс приложен в ближайшей точке (0,5; 0,3; 0) — момент
// импульса (p − c) × J = (0; 0; 0,6) при J = (−2; 0; 0).
void explosionSpinsCube() {
    World world;
    const BodyId cube = world.addBody(Body::box({0.5, 0.5, 0.5}, 1000));
    applyExplosionForce(world, {2, Real(0.3), 0}, 3, 4);
    CHECK(double((world.body(cube).linearMomentum - Vector3{-2, 0, 0}).length()) < 1e-9,
          "импульс куба (%.9f, %.9f, %.9f)", double(world.body(cube).linearMomentum.x),
          double(world.body(cube).linearMomentum.y), double(world.body(cube).linearMomentum.z));
    CHECK(double((world.body(cube).angularMomentum - Vector3{0, 0, Real(0.6)}).length()) < 1e-9,
          "момент импульса куба (%.9f, %.9f, %.9f)", double(world.body(cube).angularMomentum.x),
          double(world.body(cube).angularMomentum.y), double(world.body(cube).angularMomentum.z));
}

// Импульс push, Н·с, от одной точки, непомерный для лёгких тел: карты и звенья цепи получают тысячи м/с и сотни тысяч
// рад/с. Ответ обязан остаться числом: скорость ограничена, а поправки на гироскопический момент и на дугу сочленения
// себя не раскачивают.
void hugeImpulseStaysFinite(const char* name, World world, Vector3 center, Real push) {
    run(world, 5);
    for (size_t i = 0; i < world.bodies().size(); ++i) {
        Body& body = world.body(world.idAt(int(i)));
        const Vector3 away = body.position - center;
        const Vector3 corner = body.position + body.orientation.rotate(Real(0.5) * body.shape->coreExtents());
        if (!body.hasInfiniteMass()) applyImpulse(body, (push / away.length()) * away, corner);
    }
    run(world, 20);
    for (const Body& body : world.bodies())
        CHECK(std::isfinite(double(body.position.x + body.position.y + body.position.z)),
              "%s после толчка %.0f Н·с: положение тела — не число", name, double(push));
}

void hugeImpulsesStayFinite() {
    World cards = worldOf(StepMethod::Realtime);
    cards.addBody(slab());
    for (int i = 0; i < 6; ++i)
        cards.addBody(Body::box({0.1, 0.002, 0.075}, 700, {Real(0.03 * i), Real(0.002 + 0.004 * i), 0}));

    World chain = worldOf(StepMethod::Realtime);
    BodyId last = chain.addBody(anchor());
    for (int i = 0; i < 10; ++i) { // на шарнирах, последнее звено в сто раз тяжелее
        Body link = Body::box({0.1, 0.03, 0.03}, i == 9 ? 100000 : 1000, {Real(0.1 + 0.2 * i), 0, 0});
        link.filter.group = 1;
        const BodyId id = chain.addBody(link);
        addHinge(chain, last, id, {Real(0.2 * i), 0, 0}, {0, 0, 1});
        last = id;
    }

    for (const Real push : {Real(100), Real(1000), Real(10000)}) {
        hugeImpulseStaysFinite("карты", cards, {Real(0.1), Real(-0.1), Real(0.05)}, push);
        hugeImpulseStaysFinite("цепь", chain, {Real(0.4), Real(-0.1), Real(0.05)}, push);
    }
}

// Тело без массы, движимое извне (Body::drivenVelocity, drivenSpin): идёт точно как задано.
void drivenBodyKeepsItsCourse(StepMethod method) {
    World world = worldOf(method);
    Body plate = Body::box({0.5, 0.05, 0.5}, 0, {0, 1, 0});
    plate.drivenVelocity = {0.3, -0.2, 0.1}, plate.drivenSpin = {0, 0.7, 0};
    const BodyId id = world.addBody(plate);
    Body ball = Body::sphere(0.1, 1000, {0.1, 3, 0}); // падает на плиту и скатывается: плите всё равно
    world.addBody(ball);
    run(world, 60);
    const Body& now = world.body(id);
    const double off = double((now.position - Vector3{Real(0.3), Real(0.8), Real(0.1)}).length());
    CHECK(off < (isExact(method) ? 1e-12 : 1e-6), "%s шаг: движимое тело ушло от x₀ + v t на %.2e м", nameOf(method),
          off);
    CHECK(std::fabs(turnOf(now) - 0.7) < (isExact(method) ? 1e-10 : 1e-6),
          "%s шаг: движимое тело повернулось на %.12f рад вместо 0,7", nameOf(method), turnOf(now));
    CHECK(now.drivenVelocity.x == Real(0.3) && now.drivenSpin.y == Real(0.7),
          "%s шаг: шаг изменил заданную скорость движимого тела", nameOf(method));
}

// Ящик на плите, которая рывком пошла со скоростью v: трение разгоняет его с ускорением μ g, и он
// отстаёт на v² / 2 μ g. slip — допуск отставания, относительный.
void frictionCarriesBodyAlong(StepMethod method, double slip) {
    World world = worldOf(method);
    Body plate = Body::box({4, 0.1, 1}, 0, {2, -0.1, 0});
    plate.drivenVelocity = {1, 0, 0};
    world.addBody(plate);
    const BodyId crate = world.addBody(Body::box({0.2, 0.1, 0.2}, 1000, {0, 0.1, 0}));
    run(world, 60);
    const double behind = 1 - double(world.body(crate).position.x), expected = 1 / (2 * 0.5 * 9.81);
    CHECK(std::fabs(behind - expected) < slip * expected,
          "%s шаг: ящик отстал от плиты на %.5f м вместо %.5f (допуск %.0e)", nameOf(method), behind, expected, slip);
    CHECK(std::fabs(double(world.body(crate).linearVelocity().x) - 1) < 1e-3,
          "%s шаг: ящик на плите идёт со скоростью %.5f м/с вместо 1", nameOf(method),
          double(world.body(crate).linearVelocity().x));
}

// Подъёмник: плита идёт вверх со скоростью 0,5 м/с, ящик стоит на ней. gap — допуск зазора и входа, м.
void liftCarriesBody(StepMethod method, double gap) {
    World world = worldOf(method);
    Body plate = Body::box({0.5, 0.1, 0.5}, 0, {0, -0.1, 0});
    plate.drivenVelocity = {0, 0.5, 0};
    const BodyId lift = world.addBody(plate);
    Body crate = Body::box({0.2, 0.2, 0.2}, 1000, {0, 0.2, 0});
    crate.linearMomentum = {0, Real(0.5) / crate.mass.inverseMass, 0};
    const BodyId id = world.addBody(crate);
    run(world, 60);
    const double apart = double(world.body(id).position.y - world.body(lift).position.y) - 0.3;
    CHECK(std::fabs(apart) < gap, "%s шаг: ящик на подъёмнике разошёлся с плитой на %.2e м (допуск %.0e)",
          nameOf(method), apart, gap);
    CHECK(std::fabs(double(world.body(id).linearVelocity().y) - 0.5) < 1e-3,
          "%s шаг: ящик на подъёмнике идёт вверх со скоростью %.5f м/с вместо 0,5", nameOf(method),
          double(world.body(id).linearVelocity().y));
}

// Поворотный стол: ящик на диске, вращающемся с ω = 1 рад/с, на радиусе 0,5 м держится трением
// (ω² r = 0,5 м/с² при μ g = 4,9) и за оборот возвращается на место. Возвращает, на сколько он ушёл, м;
// stepsPerFrame — во сколько раз шаг мельче 1/60.
double turntableDrift(StepMethod method, int stepsPerFrame) {
    World world = worldOf(method);
    Body table = Body::cylinder(0.05, 1, 0, {0, -0.05, 0});
    table.drivenSpin = {0, 1, 0};
    world.addBody(table);
    Body crate = Body::box({0.1, 0.1, 0.1}, 1000, {0.5, 0.1, 0});
    crate.linearMomentum = {0, 0, Real(-0.5) / crate.mass.inverseMass}; // ω × r при ω вдоль Y
    crate.angularMomentum = {0, 1 / crate.mass.inverseInertia.y, 0};
    const BodyId id = world.addBody(crate);
    const int steps = 377 * stepsPerFrame; // 2π с при шаге 1/60: 376,99 шага
    for (int k = 0; k < steps; ++k) world.step(Real(1) / (60 * stepsPerFrame));
    const double angle = 377 / 60.0;
    const Vector3 expected{Real(0.5 * std::cos(angle)), Real(0.1), Real(-0.5 * std::sin(angle))};
    return double((world.body(id).position - expected).length());
}

// Точный шаг держит ящик на столе во втором порядке по шагу: пара с малым остатком скольжения считается
// прилипшей и решается с уходом точки касания от вращения опоры (ContactAssembly::addFriction, H113).
// Основной шаг — в первом порядке, с подшагом 1/480.
void turntableCarriesBody() {
    const double exact = turntableDrift(StepMethod::Exact, 1), halved = turntableDrift(StepMethod::Exact, 2);
    const double fast = turntableDrift(StepMethod::Realtime, 1);
    CHECK(exact < 1e-3, "точный шаг: ящик на поворотном столе за оборот ушёл на %.2e м (допуск 1e-3)", exact);
    CHECK(halved < exact / 3,
          "точный шаг на поворотном столе не второго порядка: уход %.2e м при шаге 1/60 и %.2e при 1/120", exact,
          halved);
    CHECK(fast < 1e-2, "основной шаг: ящик на поворотном столе за оборот ушёл на %.2e м (допуск 1e-2)", fast);
}

// Ящик едет на поворотном столе: плечи его площадки обязаны поворачиваться со столом, иначе он уходит к краю (у Box3D
// уходит).
void realtimeStepTurntableCarries() {
    World world = worldOf(StepMethod::Realtime);
    world.settings.substeps = 8;
    world.addBody(slab());
    Body table = Body::box({0.8, 0.05, 0.8}, 0, {0, 0.05, 0});
    table.drivenSpin = {0, 1, 0};
    world.addBody(table);
    Body rider = Body::box({0.1, 0.1, 0.1}, 1000, {0.5, Real(0.2), 0});
    rider.linearMomentum = {0, 0, Real(-0.5) / rider.mass.inverseMass};
    rider.angularMomentum = {0, 1 / rider.mass.inverseInertia.y, 0};
    const BodyId id = world.addBody(rider);
    run(world, 240);
    const Vector3 at = world.body(id).position;
    const double away = std::sqrt(double(at.x * at.x + at.z * at.z)) - 0.5;
    CHECK(std::fabs(away) < 1e-3, "шаг как Box3D: ящик ушёл с поворотного стола на %.2f мм", 1e3 * away);
}

// Движимая стенка толкает свободный ящик без тяжести: ящик уходит с её скоростью, стенка своей не меняет.
void drivenWallPushes(StepMethod method, double depth) {
    World world = weightless(method);
    Body wall = Body::box({0.05, 1, 1}, 0, {-0.5, 0, 0});
    wall.drivenVelocity = {2, 0, 0};
    const BodyId pusher = world.addBody(wall);
    const BodyId crate = world.addBody(Body::box({0.2, 0.2, 0.2}, 1000, {0, 0, 0}));
    run(world, 60);
    const double speed = double(world.body(crate).linearVelocity().x),
                 into = double(world.body(pusher).position.x) + 0.05 - (double(world.body(crate).position.x) - 0.2);
    CHECK(std::fabs(speed - 2) < (isExact(method) ? 1e-6 : 1e-3),
          "%s шаг: ящик от движимой стенки идёт со скоростью %.8f м/с вместо 2", nameOf(method), speed);
    CHECK(into < depth, "%s шаг: движимая стенка вошла в ящик на %.2e м (допуск %.0e)", nameOf(method), into, depth);
    CHECK(std::fabs(double(world.body(pusher).position.x) - 1.5) < (isExact(method) ? 1e-12 : 1e-6),
          "%s шаг: ящик сбил движимую стенку с пути: x = %.12f вместо 1,5", nameOf(method),
          double(world.body(pusher).position.x));
}

// Движимое тело будит спящий остров до касания и не проходит сквозь него.
void drivenBodyWakes() {
    World world = withSleepingCube();
    const BodyId cube{1};
    Body wall = Body::box({0.05, 0.3, 0.5}, 0, {-1, 0.35, 0});
    wall.drivenVelocity = {1, 0, 0};
    world.addBody(wall);
    run(world, 90);
    CHECK(world.report().asleep == 0, "движимая стенка не разбудила куб");
    CHECK(double(world.body(cube).position.x) > 0.6, "движимая стенка прошла сквозь спящий куб: x = %.4f м",
          double(world.body(cube).position.x));
}

// Допуски записаны до кода. Точный шаг не считает событием остановку скольжения, если трения хватает до конца
// отрезка, и путь ошибается до μ g h² / 8 = 0,17 мм: отсюда 2e-3 у ящика на плите, хуже стать не должно.
void forcesAct() {
    forceMovesFreeBody(StepMethod::Exact, 1e-9);
    forceMovesFreeBody(StepMethod::Realtime, 5e-3);
    for (const StepMethod method : kStepMethods) forceLastsOneStep(method);
    for (const StepMethod method : kStepMethods) forceBalancesWeight(method);
    forcedBodyMeetsWall(StepMethod::Exact, 1e-6);
    forcedBodyMeetsWall(StepMethod::Realtime, 6e-3); // основной шаг ставит пулю с допуском 5 мм
    forceWakes();
}

void drivenBodies() {
    for (const StepMethod method : kStepMethods) drivenBodyKeepsItsCourse(method);
    frictionCarriesBodyAlong(StepMethod::Exact, 2e-3);
    frictionCarriesBodyAlong(StepMethod::Realtime, 3e-2);
    liftCarriesBody(StepMethod::Exact, 1e-6);
    liftCarriesBody(StepMethod::Realtime, 2e-4);
    turntableCarriesBody();
    drivenWallPushes(StepMethod::Exact, 1e-6);
    drivenWallPushes(StepMethod::Realtime, 1e-4);
    drivenBodyWakes();
}

// Сила, с которой тело lower держит тело upper: сумма по точкам касания, Н.
Vector3 supportForce(const World& world, BodyId lower, BodyId upper) {
    Vector3 sum;
    for (const PointForce& force : contactForces(world)) {
        const Vector3 onB = force.normalForce * force.normal + force.friction;
        if (force.a == lower && force.b == upper) sum += onB;
        if (force.a == upper && force.b == lower) sum += -1 * onB;
    }
    return sum;
}

// Стопка из трёх кубов по 64 кг стоит: каждая опора держит вес всего, что над ней. Допуск — 1 % веса куба. Уснувший
// остров основного шага показывает те же силы.
void contactsCarryWeight(StepMethod method, bool sleeping) {
    World world = worldOf(method);
    world.sleeping = sleeping;
    CHECK(contactForces(world).empty(), "%s шаг: силы касаний до первого шага", nameOf(method));
    world.addBody(slab());
    for (int i = 0; i < 3; ++i) world.addBody(Body::box({0.2, 0.2, 0.2}, 1000, {0, Real(0.2 + 0.4 * i), 0}));
    run(world, 120);
    CHECK(world.asleep(BodyId(1)) == sleeping, "%s шаг: стопка %s", nameOf(method), sleeping ? "не уснула" : "спит");
    const double weight = 64 * 9.81;
    for (int i = 0; i < 3; ++i) {
        const Vector3 force = supportForce(world, BodyId(i), BodyId(i + 1));
        CHECK((force - Vector3{0, Real((3 - i) * weight), 0}).length() < 0.01 * weight,
              "%s шаг, опора %d: сила (%.2f %.2f %.2f) Н, ждали %.2f", nameOf(method), i, double(force.x),
              double(force.y), double(force.z), (3 - i) * weight);
    }
}

// Куб стоит на полу, а тяжесть наклонена на треть: трение держит его поперёк. Сила опоры целиком — минус вес.
void contactsShowFriction(StepMethod method) {
    World world = worldOf(method);
    world.gravity = {3, -9, 0};
    world.addBody(slab());
    const BodyId cube = world.addBody(Body::box({0.2, 0.2, 0.2}, 1000, {0, 0.2, 0}));
    run(world, 60);
    const Vector3 force = supportForce(world, BodyId(0), cube);
    CHECK((force - Vector3{-192, 576, 0}).length() < 6,
          "%s шаг: опора с трением (%.2f %.2f %.2f) Н, ждали (-192 576 0)", nameOf(method), double(force.x),
          double(force.y), double(force.z));
}

// Взрыв и толчок будят спящий куб и дают ему тот же импульс, что бодрствующему.
void blastWakesSleeper(StepMethod method) {
    Vector3 momentum[2];
    for (const bool sleeps : {false, true}) {
        World world = worldOf(method);
        world.sleeping = sleeps;
        world.addBody(slab());
        const BodyId cube = world.addBody(Body::box({0.5, 0.5, 0.5}, 1000, {0, 0.5, 0}));
        if (sleeps) run(world, 60);
        CHECK(world.asleep(cube) == sleeps, "%s: куб уснул не так, как задумано", nameOf(method));
        CHECK(applyExplosionForce(world, {0, 0.5, 1}, 2, 1000) == 1, "%s: взрыв не задел куб", nameOf(method));
        CHECK(!world.asleep(cube), "%s: взрыв не разбудил куб", nameOf(method));
        momentum[sleeps] = world.body(cube).linearMomentum;
    }
    CHECK(momentum[0].length() > 0 && (momentum[1] - momentum[0]).length() < 1e-3 * momentum[0].length(),
          "%s: спящему достался другой импульс", nameOf(method));
}

// Спящий куб рисуется подвижным, как и бодрствующий.
void sleeperIsDrawnMoving(StepMethod method) {
    World world = worldOf(method);
    world.sleeping = true;
    world.addBody(slab());
    const BodyId cube = world.addBody(Body::box({0.5, 0.5, 0.5}, 1000, {0, 0.5, 0}));
    run(world, 60);
    CHECK(world.asleep(cube), "%s: куб не уснул", nameOf(method));
    int moving = 0;
    for (const DebugLine& line : debugBodyGeometry(world).lines) moving += line.kind == DebugKind::Shape;
    CHECK(moving == 12, "%s: подвижных рёбер %d вместо 12", nameOf(method), moving);
    CHECK(debugText(world).find("тело 1: спит") != std::string::npos, "%s: в тексте спящий не назван", nameOf(method));
}

// Отладка показывает касания самого шага, а не найденные ею заново: у куба, скользящего со скоростью 3 м/с, отметка
// стоит в каждой точке, где решатель приложил силу. Поиск по позам конца кадра ошибся бы в шаге Realtime на 5 см.
void markersAreThoseOfTheStep(StepMethod method) {
    World world = worldOf(method);
    world.addBody(slab(50));
    Body cube = Body::box({0.5, 0.5, 0.5}, 1000, {0, 0.5, 0});
    cube.linearMomentum = {3 / cube.mass.inverseMass, 0, 0};
    world.addBody(cube);
    run(world, 5);

    const DebugGeometry shown = debugGeometry(world);
    const std::vector<PointForce> forces = contactForces(world);
    CHECK(!forces.empty(), "%s: куб не давит на пол", nameOf(method));
    for (const PointForce& force : forces) {
        double nearest = 1;
        for (const DebugPoint& point : shown.points)
            nearest = std::min(nearest, double((point.position - force.position).length()));
        CHECK(nearest < 1e-3, "%s: до ближайшей отметки %.4f м", nameOf(method), nearest);
    }
}

// Куб в сантиметре над полом: решатель уже взял четыре точки, но касания ещё нет, и отметки у них другие.
void awaitedPointsDiffer() {
    World world = worldOf(StepMethod::Realtime);
    world.addBody(slab());
    world.addBody(Body::box({0.5, 0.5, 0.5}, 1000, {0, 0.51, 0}));
    world.step(kFrame);
    int awaited = 0, touching = 0;
    for (const DebugPoint& point : debugGeometry(world).points)
        (point.kind == DebugKind::AwaitedPoint ? awaited : touching) += 1;
    CHECK(awaited == 4 && touching == 0, "точек заранее %d, касающихся %d, ждали 4 и 0", awaited, touching);
}

} // namespace

void forceTests() {
    forcesAct();
    shadowsHaveTheirArea();
    explosionPushesAlongItsRay();
    explosionSpinsCube();
    hugeImpulsesStayFinite();
    drivenBodies();
    realtimeStepTurntableCarries();
    for (const StepMethod method : kStepMethods) {
        contactsCarryWeight(method, false);
        contactsShowFriction(method);
    }
    contactsCarryWeight(StepMethod::Realtime, true);
    for (const StepMethod method : kStepMethods) {
        blastWakesSleeper(method);
        sleeperIsDrawnMoving(method);
        markersAreThoseOfTheStep(method);
    }
    awaitedPointsDiffer();
}
