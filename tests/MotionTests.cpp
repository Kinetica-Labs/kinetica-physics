// Свободное движение: без касаний ответ известен точно.
#include "Check.hpp"
#include "TestWorld.hpp"

#include "dynamics/Integrator.hpp"

#include <cmath>

namespace {
using namespace kp;
using namespace kp::test;

// Брусок без сил, раскрученный около средней (неустойчивой) главной оси, 100 с.
// Возвращает наибольшую за прогон относительную ошибку энергии; проверяет, что момент импульса
// сохранился побитово — его никто не трогает.
double worstEnergyError(int stepsPerSecond) {
    World world = weightless();
    Body body;
    body.mass = MassProperties::box({0.1, 0.2, 0.4}, 1000);
    const Vector3 spin{0.01, 5, 0.01};
    body.angularMomentum = {spin.x / body.mass.inverseInertia.x, spin.y / body.mass.inverseInertia.y,
                            spin.z / body.mass.inverseInertia.z};
    const BodyId id = world.addBody(body);
    const Real energy = kineticEnergyOf(world.body(id));

    double worst = 0;
    for (int step = 0; step < stepsPerSecond * 100; ++step) {
        world.step(1.0 / stepsPerSecond);
        worst = std::fmax(worst, std::fabs(kineticEnergyOf(world.body(id)) - energy) / energy);
    }
    const Vector3 linearMomentum = world.body(id).angularMomentum;
    CHECK(linearMomentum.x == body.angularMomentum.x && linearMomentum.y == body.angularMomentum.y &&
              linearMomentum.z == body.angularMomentum.z,
          "момент импульса свободного тела изменился");
    return worst;
}

// Правило средней точки — метод второго порядка: вдвое меньший шаг обязан давать вчетверо
// меньшую ошибку энергии. Проверяется порядок, а не подобранный порог: если ошибка перестанет
// падать с шагом, в методе появилась ошибка, от шага не зависящая.
void freeRotationConserves() {
    // Порядок точности проверяется на мелких шагах: при крупных интегратор сам делит быстрое
    // вращение на части (kMaxTurn), и ошибка от шага зависит уже не по степенному закону.
    const double coarse = worstEnergyError(60), fine = worstEnergyError(600), finest = worstEnergyError(1200);
    CHECK(fine / finest > 14 && fine / finest < 18, "порядок по шагу: ошибка упала в %.2f раза вместо 16",
          fine / finest);
    CHECK(coarse < 1e-5, "ошибка энергии при шаге 1/60 с: %.3g", coarse);
    std::printf(
        "  свободное вращение, 100 с: наибольшая ошибка энергии %.2e при шаге 1/60, %.2e при 1/600, %.2e при 1/1200 "
        "(в %.2f раза меньше); момент импульса побитово прежний\n",
        coarse, fine, finest, fine / finest);
}

// Свободное падение: при постоянной силе схема даёт точную параболу — и скорость g t, и высоту
// −g t²/2 — при любом шаге.
void freeFall() {
    World world;
    Body body;
    body.mass = MassProperties::sphere(0.1, 1000);
    const BodyId id = world.addBody(body);
    run(world, 120);
    CHECK_NEAR(world.body(id).linearVelocity().y, -9.81 * 2, 1e-12);
    CHECK_NEAR(world.body(id).position.y, -0.5 * 9.81 * 2 * 2, 1e-12);
}

// Собственные синус и косинус сверяются с библиотечными (в проверках библиотека разрешена) на
// углах от долей радиана до сотен оборотов.
void sineAndCosine() {
    double worst = 0, worstIdentity = 0;
    for (int k = -200000; k <= 200000; ++k) {
        const double angle = k * 0.01 + 1e-3 * k * k / 200000.0;
        const SinCos value = sinCos(angle);
        worst = std::fmax(worst,
                          std::fmax(std::fabs(value.sin - std::sin(angle)), std::fabs(value.cos - std::cos(angle))));
        worstIdentity = std::fmax(worstIdentity, std::fabs(value.sin * value.sin + value.cos * value.cos - 1));
    }
    CHECK(worst < 4e-16, "синус или косинус отличается от библиотечного на %.3e", worst);
    CHECK(worstIdentity < 4e-16, "sin² + cos² отличается от единицы на %.3e", worstIdentity);

    // Обратная функция: угол по синусу и косинусу, на всей окружности и при любой длине вектора.
    double worstAngle = 0;
    for (int k = -314159; k <= 314159; ++k) {
        const double angle = k * 1e-5, length = 0.3 + 1e-5 * (k + 314159);
        worstAngle = std::fmax(
            worstAngle,
            std::fabs(double(kp::atan2(Real(length * std::sin(angle)), Real(length * std::cos(angle)))) - angle));
    }
    CHECK(worstAngle < 1e-15, "угол по синусу и косинусу отличается от истинного на %.3e", worstAngle);
}

// Шар вращается с постоянной угловой скоростью: за время t он обязан повернуться ровно на ω t —
// и при 5 рад/с, и при 300 рад/с, когда за один шаг набегает пять радиан.
void rotationKeepsPhase() {
    for (double speed : {5.0, 30.0, 100.0, 300.0}) {
        Body body = Body::sphere(0.1, 1000);
        body.angularMomentum = {0, 0, speed / body.mass.inverseInertia.z};
        const int steps = 600; // 10 с
        for (int step = 0; step < steps; ++step) integratePose(body, Real(1) / 60);
        // Ориентация — поворот вокруг Z на угол ω t: кватернион (cos, 0, 0, sin) половинного угла.
        const double half = 0.5 * speed * steps / 60.0;
        const double error = std::fmin(
            std::hypot(body.orientation.w - std::cos(half), body.orientation.z - std::sin(half)),
            std::hypot(body.orientation.w + std::cos(half), body.orientation.z + std::sin(half)));
        CHECK(error < 1e-11, "при %g рад/с ориентация за 10 с ушла на %.3e", speed, error);
    }
}

// Свободный куб без тяжести вращается со 100 рад/с: шаг как Box3D срезает его до π/4 за кадр (47,12 рад/с при 60 Гц), а
// с allowFastRotation не трогает, как b3_allowFastRotation у Box3D.
void realtimeStepFastRotation() {
    for (const bool fast : {false, true}) {
        World world = weightless(StepMethod::Realtime);
        Body wheel = Body::box({0.1, 0.1, 0.1}, 1000);
        wheel.angularMomentum = {0, 0, Real(100) / wheel.mass.inverseInertia.z};
        wheel.allowFastRotation = fast;
        world.addBody(wheel);
        run(world, 10);
        const double spin = double(world.bodies()[0].angularVelocity().length()),
                     expected = fast ? 100 : 0.25 * double(kPi) * 60;
        CHECK(std::fabs(spin - expected) < 1e-3 * expected,
              "шаг как Box3D, allowFastRotation %d: %.3f рад/с вместо %.3f", int(fast), spin, expected);
    }
}

// Сопротивление среды (Body::linearDamping, angularDamping): скорость свободного тела убывает как
// e^(−c t). Шаг считает v ← v / (1 + h c), поэтому показатель занижен на долю c h / 2 — допуск взят
// из этой оценки, а не подобран. И главное свойство вязкого затухания: оно не создаёт покоя — куб на
// ребре, отклонённый на 0,1°, падает (теория без затухания — 1,04 с), а не замирает.
void dampingDecaysAndDoesNotHold() {
    const Real c = Real(0.5), dt = Real(1) / 60, time = 2;
    for (const StepMethod method : kStepMethods) {
        World world = weightless(method);
        Body ball = Body::sphere(Real(0.2), 1000);
        ball.linearDamping = ball.angularDamping = c;
        ball.linearMomentum = {3 / ball.mass.inverseMass, 0, 0};
        ball.angularMomentum = {0, 2 / ball.mass.inverseInertia.y, 0};
        const BodyId id = world.addBody(ball);
        for (int step = 0; step < 120; ++step) world.step(dt);
        const Real h = isExact(method) ? dt : dt / world.settings.substeps;
        CHECK_NEAR(std::log(double(world.body(id).linearVelocity().x) / 3), -double(c * time),
                   double(c * time * c * h / 2) * 1.01);
        CHECK_NEAR(std::log(double(world.body(id).angularVelocity().y) / 2), -double(c * time),
                   double(c * time * c * h / 2) * 1.01);
    }
    World world = worldOf(StepMethod::Realtime);
    world.addBody(slab(10));
    const double reach = 0.2 * std::sqrt(2.0), tilt = 0.1 * 3.14159265358979 / 180;
    Body cube = Body::box({0.2, 0.2, 0.2}, 1000, {Real(reach * std::sin(tilt)), Real(reach * std::cos(tilt)), 0});
    cube.orientation = Quaternion::fromRotationVector({0, 0, Real(-(3.14159265358979 / 4 + tilt))});
    cube.linearDamping = cube.angularDamping = c;
    const BodyId id = world.addBody(cube);
    for (int step = 0; step < 120; ++step) world.step(dt);
    CHECK(world.body(id).position.y < Real(0.25), "куб на ребре не упал за 2 с: высота центра %.3f м",
          double(world.body(id).position.y));
}

// Кубик 1 кг со стороной 10 см в воздухе. Допуски записаны до прогона: точный шаг — предел double, основной считает
// скорость во float и ведёт кадр по параболе, его ошибка h² Δa / 12 — около 15 мкм за секунду падения.
Body cubeInAir(Vector3 position = {}) {
    Body cube = Body::box({0.05, 0.05, 0.05}, 1000, position);
    cube.airDrag = Real(0.0063);
    return cube;
}

// Падение с места: v = V th(g t / V), путь = V² / g · ln ch(g t / V), V = √(m g / airDrag).
void fallThroughAir() {
    const double g = 9.81, limit = std::sqrt(g / 0.0063);
    for (const StepMethod method : kStepMethods) {
        World world = worldOf(method);
        const BodyId id = world.addBody(cubeInAir());
        double worst = 0;
        for (int frame = 1; frame <= 60; ++frame) {
            world.step(kFrame);
            const double path = limit * limit / g * std::log(std::cosh(g * frame / 60 / limit));
            worst = std::max(worst, std::fabs(double(world.body(id).position.y) + path));
        }
        CHECK(worst < (isExact(method) ? 1e-13 : 3e-5), "%s шаг, падение в воздухе: ошибка %.3g м", nameOf(method),
              worst);
        CHECK_NEAR(double(world.body(id).linearVelocity().y), -limit * std::tanh(g / limit),
                   isExact(method) ? 1e-13 : 1e-5);
    }
}

// Бросок под углом: формулы нет, поэтому один шаг сверяется с тысячей мелких. Пушинка падает с предельной скоростью.
void throwThroughAir() {
    Body cube = cubeInAir();
    cube.linearMomentum = {4, 3, 1};
    const Vector3 gravity{0, Real(-9.81), 0};
    const AirFlight whole = flyThroughAir(cube, gravity, kFrame);
    Vector3 shift;
    for (int part = 0; part < 1000; ++part) {
        const AirFlight flight = flyThroughAir(cube, gravity, kFrame / 1000);
        shift += flight.shift;
        cube.linearMomentum += (1 / cube.mass.inverseMass) * flight.gain;
    }
    CHECK((whole.shift - shift).length() < 1e-14, "бросок в воздухе: %.3g м", double((whole.shift - shift).length()));

    for (const StepMethod method : kStepMethods) {
        World world = worldOf(method);
        Body feather = cubeInAir();
        feather.airDrag = 1000;
        const BodyId id = world.addBody(feather);
        run(world, 60);
        CHECK_NEAR(double(world.body(id).linearVelocity().y), -std::sqrt(9.81 / 1000), 1e-6);
    }
}

// Стоящему кубику воздух не мешает: ответ прежний до бита. Скользящий без трения тормозит как v / (1 + k v t).
void airOnTheFloor() {
    for (const StepMethod method : kStepMethods) {
        Vector3 rest[2];
        for (const bool hasAir : {false, true}) {
            World world = worldOf(method);
            world.addBody(slab());
            Body cube = cubeInAir({0, Real(0.05), 0});
            if (!hasAir) cube.airDrag = 0;
            const BodyId id = world.addBody(cube);
            run(world, 60);
            rest[hasAir] = world.body(id).position;
        }
        CHECK(rest[0] == rest[1], "%s шаг: стоящий кубик сдвинулся от воздуха", nameOf(method));

        World world = worldOf(method);
        world.addBody(slab(20));
        Body cube = cubeInAir({0, Real(0.05), 0});
        cube.friction = 0;
        cube.linearMomentum.x = 10;
        const BodyId id = world.addBody(cube);
        run(world, 60);
        CHECK_NEAR(double(world.body(id).linearVelocity().x), 10 / (1 + 0.0063 * 10), 1e-4);
    }
}

// Ведомый винт — тело без массы с заданным вращением 100 рад/с. С allowFastRotation предел в π/4 за кадр его
// не держит. Подшаг h складывает кватернион с его производной и нормирует, поэтому поворот за него — 2 atan(ω h / 2):
// 1,6607 рад за кадр вместо 1,6667.
void drivenPropellerTurnsFast() {
    World world = weightless(StepMethod::Realtime);
    Body propeller = Body::box({0.5, 0.1, 0.1}, 0);
    propeller.drivenSpin = {0, 0, 100};
    propeller.allowFastRotation = true;
    const BodyId id = world.addBody(propeller);
    run(world, 1);
    const Vector3 blade = world.body(id).orientation.rotate({1, 0, 0});
    const int substeps = world.settings.substeps;
    const double expected = 2 * substeps * std::atan(100.0 / (60 * substeps) / 2);
    CHECK_NEAR(std::atan2(double(blade.y), double(blade.x)), expected, 1e-5);
}

} // namespace

void motionTests() {
    fallThroughAir();
    throwThroughAir();
    airOnTheFloor();
    freeRotationConserves();
    freeFall();
    sineAndCosine();
    rotationKeepsPhase();
    realtimeStepFastRotation();
    dampingDecaysAndDoesNotHold();
    drivenPropellerTurnsFast();
}
