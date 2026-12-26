// Тела на полу и друг на друге: отскок, скольжение, качение, покой.
#include "Check.hpp"
#include "TestWorld.hpp"

#include "collision/PairFinder.hpp"
#include "collision/shapes/ConvexHull.hpp"
#include "collision/shapes/Sphere.hpp"

#include <algorithm>
#include <cmath>

namespace {
using namespace kp;
using namespace kp::test;

Body solid(std::shared_ptr<const ConvexShape> shape, MassProperties mass, Vector3 position, Real friction = 0.5,
           Real restitution = 0) {
    Body body;
    body.shape = std::move(shape);
    body.mass = mass;
    body.position = position;
    body.friction = friction;
    body.restitution = restitution;
    return body;
}
// Неподвижная плита с верхней гранью на высоте ноль.
Body ground(Real friction = 0.5, Real restitution = 0) {
    return solid(std::make_shared<ConvexHull>(ConvexHull::box({100, 0.5, 100})), {}, {0, -0.5, 0}, friction,
                 restitution);
}

// Шар падает с высоты H и отскакивает на e² H: скорость после удара равна e v.
void bounceHeight() {
    for (double e : {0.5, 1.0}) {
        World world;
        world.addBody(ground(0.5, e));
        const BodyId ball = world.addBody(
            solid(std::make_shared<Sphere>(0.1), MassProperties::sphere(0.1, 1000), {0, 1.1, 0}, 0.5, e));
        bool bounced = false;
        double apex = 0;
        for (int step = 0; step < 600 * 2; ++step) {
            world.step(1.0 / 600);
            const double climb = world.body(ball).linearVelocity().y;
            bounced = bounced || climb > 0;
            if (bounced && climb < 0) break;
            if (bounced) apex = std::fmax(apex, world.body(ball).position.y - 0.1);
        }
        CHECK_NEAR(apex, e * e, 2e-3);
    }
}

// Брусок на склоне: сила тяжести наклонена на угол θ, спуск направлен под 45° к осям — там, где
// квадратное приближение трения ошибалось бы в √2 раз. Ниже arctg μ брусок стоит, выше —
// проходит путь g (sin θ − μ cos θ) T² / 2.
void slope() {
    const double mu = 0.5, seconds = 2, critical = std::atan(mu), s45 = std::sqrt(0.5);
    for (double offset : {-1.0, 1.0}) {
        const double theta = critical + offset * 3.14159265358979323846 / 180;
        World world;
        world.gravity = {9.81 * std::sin(theta) * s45, -9.81 * std::cos(theta), 9.81 * std::sin(theta) * s45};
        world.addBody(ground(mu));
        const BodyId block = world.addBody(solid(std::make_shared<ConvexHull>(ConvexHull::box({0.2, 0.05, 0.2})),
                                                 MassProperties::box({0.2, 0.05, 0.2}, 500), {0, 0.05, 0}, mu));
        run(world, 120);
        const Vector3 moved = world.body(block).position - Vector3{0, 0.05, 0};
        const double along = (moved.x + moved.z) * s45, sideways = (moved.x - moved.z) * s45;
        const double expected = offset < 0 ? 0
                                           : 0.5 * 9.81 * (std::sin(theta) - mu * std::cos(theta)) * seconds * seconds;
        CHECK_NEAR(along, expected, 1e-3 * expected + 1e-6);
        CHECK_NEAR(sideways, 0, 1e-6);
    }
}

// Шар летит со скоростью 10 км/с на плиту толщиной 1 мм: за шаг он проходит 167 м. Плита не
// пробита, а скорость после упругого удара равна скорости до него.
void thinPlate() {
    World world = weightless();
    world.addBody(solid(std::make_shared<ConvexHull>(ConvexHull::box({0.0005, 1, 1})), {}, {}, 0, 1));
    Body ball = solid(std::make_shared<Sphere>(0.1), MassProperties::sphere(0.1, 1000), {-1, 0, 0}, 0, 1);
    const double speed = 1e4;
    ball.linearMomentum = {speed / ball.mass.inverseMass, 0, 0};
    const BodyId id = world.addBody(ball);
    for (int step = 0; step < 3; ++step) {
        world.step(kFrame);
        CHECK(world.body(id).position.x < 0, "шар прошёл сквозь плиту: x = %g", world.body(id).position.x);
    }
    CHECK_NEAR(world.body(id).linearVelocity().x, -speed, 1e-9 * speed);
}

// Два бруска сталкиваются под углом без внешних сил, с трением и неполным отскоком. Импульсы
// прикладываются к обоим телам в одной точке с противоположным знаком, поэтому суммарные импульс
// и момент импульса относительно начала координат не меняются.
void collisionConservesMomenta() {
    World world = weightless();
    Body a = solid(std::make_shared<ConvexHull>(ConvexHull::box({0.3, 0.2, 0.1})),
                   MassProperties::box({0.3, 0.2, 0.1}, 800), {-1, 0.05, 0}, 0.4, 0.5);
    Body b = solid(std::make_shared<ConvexHull>(ConvexHull::box({0.1, 0.25, 0.2})),
                   MassProperties::box({0.1, 0.25, 0.2}, 1500), {1, -0.1, 0.07}, 0.4, 0.5);
    a.linearMomentum = {3 / a.mass.inverseMass, 0, 0};
    b.linearMomentum = {-2 / b.mass.inverseMass, 0.3 / b.mass.inverseMass, 0};
    a.angularMomentum = {0.01, 0.02, -0.03};
    const BodyId ia = world.addBody(a), ib = world.addBody(b);
    const auto total = [&](Vector3& linear, Vector3& angular) {
        linear = {}, angular = {};
        for (BodyId id : {ia, ib}) {
            const Body& body = world.body(id);
            linear += body.linearMomentum;
            angular += body.angularMomentum + body.position.cross(body.linearMomentum);
        }
    };
    Vector3 linear0, angular0, linear, angular;
    total(linear0, angular0);
    int segments = 0;
    for (int step = 0; step < 120; ++step) world.step(kFrame), segments += world.report().segments;
    total(linear, angular);
    CHECK(segments > 120, "столкновения не было: шаг ни разу не разделился");
    CHECK_NEAR((linear - linear0).length(), 0, 1e-12 * linear0.length());
    // Момент импульса относительно начала координат сохраняют удары и силы; раздвигание тел, вошедших
    // друг в друга, сдвигает позы без скоростей и меняет его на глубину сдвига, умноженную на импульс
    // тела. Глубина — не больше микрометра за раз.
    CHECK_NEAR((angular - angular0).length(), 0, 1e-4);
}

// Куб падает на пол углом вперёд и перекатывается на грань. Удары неупругие, поэтому энергия
// обязана только убывать. Раньше точки, которые ещё не коснулись пола, удерживались силой опоры,
// и перекат добавлял телу до 0,5 Дж за кадр; теперь их ведёт поиск времени удара.
void rollingOntoFaceGainsNoEnergy() {
    World world;
    world.addBody(slab());
    Body cube = Body::box({0.3, 0.3, 0.3}, 1000, {0, 2, 0});
    cube.orientation = Quaternion{1, Real(0.3), Real(0.2), Real(0.4)}.unit();
    const BodyId id = world.addBody(cube);
    const auto energy = [&] {
        const Body& b = world.body(id);
        return kineticEnergyOf(b) + Real(9.81) * b.position.y / b.mass.inverseMass;
    };
    Real previous = energy(), largestGain = 0;
    for (int frame = 0; frame < 180; ++frame) {
        world.step(kFrame);
        largestGain = std::max(largestGain, energy() - previous);
        previous = energy();
    }
    CHECK(largestGain < 1e-9, "перекат на грань добавил %.3e Дж за кадр", largestGain);
    CHECK_NEAR(world.body(id).position.y, 0.3, 2e-4); // лёг на грань, в пределах полосы касания
}

// Куб создан на сантиметр внутри пола. Его должно вытолкнуть наружу, но без скорости: тело,
// раздвинутое с настоящей скоростью, подпрыгнуло бы.
void overlapSeparatesWithoutSpeed() {
    World world;
    world.addBody(slab());
    const BodyId id = world.addBody(Body::box({0.3, 0.3, 0.3}, 1000, {0, 0.29, 0}));
    Real fastest = 0;
    for (int frame = 0; frame < 60; ++frame) {
        world.step(kFrame);
        fastest = std::max(fastest, world.body(id).linearVelocity().length());
    }
    CHECK_NEAR(world.body(id).position.y, 0.3, 2e-4); // вышел из пола и лежит в полосе касания
    CHECK(fastest < 1e-6, "раздвигание дало телу скорость %.3e м/с", fastest);
}

// Тело, лежащее на боку: ось Y тела повёрнута вдоль оси Z мира.
Body onItsSide(Body body, Real radius) {
    body.orientation = Quaternion{1, 1, 0, 0}.unit();
    body.position = {0, radius + Real(5e-5), 0};
    return body;
}

int contactPoints(const World& world) {
    int count = 0;
    for (const ContactPair& pair : PairFinder(world.bodies(), world.gravity).pairs(0))
        if (pair.inContact()) count += pair.manifold.count;
    return count;
}

// Капсула и цилиндр опираются на пол не одной точкой: капсула и цилиндр на боку — двумя, цилиндр
// на торце — четырьмя. С одной точкой лежащее тело не держится: второй конец проходит сквозь пол.
void roundShapesRestOnSeveralPoints() {
    struct Case {
        const char* name;
        Body body;
        int points;
    };
    Body standing = Body::cylinder(0.2, 0.15, 1000, {0, Real(0.2) + Real(5e-5), 0});
    const Case cases[] = {
        {"капсула на боку", onItsSide(Body::capsule(0.25, 0.1, 1000), 0.1), 2},
        {"цилиндр на боку", onItsSide(Body::cylinder(0.2, 0.15, 1000), 0.15), 2},
        {"цилиндр на торце", standing, 4},
        {"скруглённый цилиндр на торце", Body::cylinder(0.2, 0.15, 1000, {0, Real(0.2) + Real(5e-5), 0}, 0.01), 4}};
    for (const Case& c : cases) {
        World world;
        world.addBody(slab());
        const BodyId id = world.addBody(c.body);
        run(world, 120);
        CHECK(contactPoints(world) == c.points, "%s: точек контакта %d, ожидалось %d", c.name, contactPoints(world),
              c.points);
        CHECK((world.body(id).position - c.body.position).length() < 1e-9, "%s: сдвинулось на %.3e м", c.name,
              (world.body(id).position - c.body.position).length());
        CHECK(world.body(id).linearVelocity().length() < 1e-9, "%s: скорость %.3e м/с", c.name,
              world.body(id).linearVelocity().length());
    }
}

// Качение без проскальзывания: трению не с чем бороться, скорость обязана сохраняться, а тело —
// катиться по прямой. За 5 с при 1 м/с — пять метров.
void rollingKeepsSpeed() {
    struct Case {
        const char* name;
        Body body;
        Real radius;
    };
    const Case cases[] = {{"капсула", Body::capsule(0.25, 0.1, 1000), Real(0.1)},
                          {"цилиндр", Body::cylinder(0.2, 0.15, 1000), Real(0.15)},
                          {"шар", Body::sphere(0.1, 1000), Real(0.1)}};
    for (const Case& c : cases) {
        World world;
        world.addBody(slab(50));
        Body body = onItsSide(c.body, c.radius);
        body.linearMomentum = {1 / body.mass.inverseMass, 0, 0};
        const Vector3 spin = body.orientation.rotateInverse({0, 0, -1 / c.radius}), inverse = body.mass.inverseInertia;
        body.angularMomentum = body.orientation.rotate({spin.x / inverse.x, spin.y / inverse.y, spin.z / inverse.z});
        const BodyId id = world.addBody(body);
        run(world, 300);
        const Body& rolled = world.body(id);
        CHECK(std::fabs(rolled.linearVelocity().x - 1) < 1e-3, "%s: скорость стала %.6f м/с", c.name,
              rolled.linearVelocity().x);
        CHECK(std::fabs(rolled.position.x - 5) < 1e-3, "%s: путь %.6f м вместо 5", c.name, rolled.position.x);
        CHECK(std::fabs(rolled.position.z) < 1e-9, "%s: увело вбок на %.3e м", c.name, rolled.position.z);
    }
}

// Капсула лежит в ложбине между двумя неподвижными параллельными капсулами: с каждой она касается по отрезку —
// две точки.
void capsuleRestsInGroove() {
    World world;
    for (Real x : {Real(-0.12), Real(0.12)}) {
        Body log = Body::capsule(0.5, 0.1, 0, {x, 0.1, 0});
        log.orientation = Quaternion{1, 1, 0, 0}.unit();
        world.addBody(log);
    }
    // Оси верхней и нижней капсул разнесены на сумму радиусов плюс середину полосы касания.
    const Real apart = Real(0.2) + Real(5e-5), height = Real(0.1) + kp::sqrt(apart * apart - Real(0.12) * Real(0.12));
    Body top = Body::capsule(0.3, 0.1, 1000, {0, height, 0});
    top.orientation = Quaternion{1, 1, 0, 0}.unit();
    const BodyId id = world.addBody(top);
    run(world, 120);
    CHECK(contactPoints(world) == 4, "капсула в ложбине: точек контакта %d, ожидалось 4", contactPoints(world));
    CHECK((world.body(id).position - top.position).length() < 1e-9, "капсула в ложбине сдвинулась на %.3e м",
          (world.body(id).position - top.position).length());
    CHECK(world.body(id).angularVelocity().length() < 1e-9, "капсула в ложбине вращается: %.3e рад/с",
          world.body(id).angularVelocity().length());
}

// Пять цилиндров стоят стопкой торец на торце: в каждой паре — четыре точки окружности торца.
void cylindersStack() {
    World world;
    world.addBody(slab());
    const Real step = Real(0.4) + Real(5e-5);
    BodyId topId{};
    for (int k = 0; k < 5; ++k)
        topId = world.addBody(Body::cylinder(0.2, 0.15, 1000, {0, Real(0.2) + Real(5e-5) + step * k, 0}));
    const Vector3 start = world.body(topId).position;
    run(world, 120);
    CHECK(contactPoints(world) == 20, "стопка цилиндров: точек контакта %d, ожидалось 20", contactPoints(world));
    CHECK((world.body(topId).position - start).length() < 1e-9, "верхний цилиндр сдвинулся на %.3e м",
          (world.body(topId).position - start).length());
}

// Трение качения основного шага: шар радиуса r катится без скольжения со скоростью v₀, контакт
// сопротивляется моментом δ N. Из m a = f, I ε = −f r − δ N, a = ε r, I = 2/5 m r²: a = −5 δ g / (7 r),
// путь до остановки v₀² · 7 r / (10 δ g). Допуск 1 %.
void rollingBallStops() {
    const double radius = 0.1, speed = 1, arm = 1e-3, expected = speed * speed * 7 * radius / (10 * arm * 9.81);
    World world;
    world.method = StepMethod::Realtime, world.settings.rollingResistance = Real(arm);
    world.addBody(Body::box({6, 0.5, 1}, 0, {4, -0.5, 0}));
    Body ball = Body::sphere(Real(radius), 1000, {0, Real(radius), 0});
    ball.linearMomentum = {Real(speed) / ball.mass.inverseMass, 0, 0};
    ball.angularMomentum = {0, 0, Real(-speed / radius) / ball.mass.inverseInertia.x};
    const BodyId id = world.addBody(ball);
    run(world, 60 * 18);
    CHECK_NEAR(double(world.body(id).position.x), expected, 0.01 * expected);
    CHECK(double(world.body(id).linearVelocity().length()) < 1e-4, "шар с трением качения не остановился: %.2e м/с",
          double(world.body(id).linearVelocity().length()));
}

// Шаг делится на отрезки по событиям без всякого предела, поэтому события не должны повторяться
// впустую. Шар сбивает стопку: после удара кубы скользят с ничтожной скоростью, и остановка их
// скольжения предсказывалась через 5·10⁻¹⁰ с — снова и снова, шаг не кончался. Остановившаяся
// пара обязана считаться покоящейся (ContactSolver::settle).
void stepHasNoEndlessEvents() {
    World world;
    world.addBody(slab());
    for (int k = 0; k < 3; ++k) world.addBody(Body::box({0.2, 0.2, 0.2}, 1000, {0, 0.2 + 0.4 * k, 0}));
    Body ball = Body::sphere(0.15, 1000, {-2, 0.9, 0});
    ball.linearMomentum = {5 / ball.mass.inverseMass, 0, 0};
    world.addBody(ball);
    int most = 0;
    for (int step = 0; step < 90; ++step) world.step(kFrame), most = std::max(most, world.report().segments);
    std::printf("  шар сбивает стопку: отрезков в шаге не больше %d\n", most);
    CHECK(most < 200, "шаг разделился на %d отрезков", most);
}

// Куб на торце цилиндра, который шире его самого. Площадка — углы грани куба, лежащие под кругом
// торца; раньше в контакт шли только точки окружности торца, они оказывались вне грани, и куб
// проваливался.
void cubeRestsOnWiderCylinder() {
    World world;
    world.addBody(Body::cylinder(0.5, 5, 0, {0, -0.5, 0}));
    world.addBody(Body::box({0.3, 0.3, 0.3}, 1000, {0.4, 0.30005, -0.2}));
    run(world, 60);
    const Body& cube = world.bodies()[1];
    CHECK(std::fabs(double(cube.position.y) - 0.3) < 1e-4, "куб на торце цилиндра ушёл по высоте на %.3e м",
          double(cube.position.y) - 0.3);
    CHECK(cube.linearVelocity().length() < 1e-6, "куб на торце цилиндра движется со скоростью %.3e м/с",
          double(cube.linearVelocity().length()));
}

// Стопка в основном шаге стоит, осадка мягкого контакта — до миллиметра на куб.
void stackStands() {
    for (int count : {1, 3}) {
        World world = worldOf(StepMethod::Realtime);
        world.addBody(slab());
        for (int k = 0; k < count; ++k)
            world.addBody(Body::box({0.2, 0.2, 0.2}, 1000, {0, Real(0.2) + Real(0.4) * k, 0}));
        run(world, 240);
        const Body& top = world.bodies().back();
        CHECK(top.linearVelocity().length() < 1e-6 && top.angularVelocity().length() < 1e-6,
              "стопка из %d: верхний куб не в покое, %.3g м/с", count, double(top.linearVelocity().length()));
        CHECK_NEAR(top.position.y, 0.2 + 0.4 * (count - 1), 3e-3); // мягкий контакт: осадка до миллиметра на куб
        CHECK(std::hypot(double(top.position.x), double(top.position.z)) < 1e-3, "стопка из %d уехала вбок", count);
    }
}

// Шар 200 м/с летит в стену толщиной 2 см: за кадр он проходит 3,3 м. Контакт по зазору
// обязан остановить его перед стеной.
void bulletStopsAtWall() {
    World world = weightless(StepMethod::Realtime);
    world.addBody(Body::box({0.01, 2, 2}, 0, {5, 0, 0}));
    Body ball = Body::sphere(0.1, 1000, {0, 0, 0});
    ball.linearMomentum = {200 / ball.mass.inverseMass, 0, 0};
    const BodyId id = world.addBody(ball);
    double farthest = 0;
    for (int step = 0; step < 60; ++step)
        world.step(kFrame), farthest = std::fmax(farthest, double(world.body(id).position.x));
    CHECK(farthest < 4.9, "шар прошёл сквозь стену: x до %.3f м", farthest);
}

} // namespace

void contactMotionTests() {
    bounceHeight();
    slope();
    thinPlate();
    collisionConservesMomenta();
    rollingOntoFaceGainsNoEnergy();
    overlapSeparatesWithoutSpeed();
    roundShapesRestOnSeveralPoints();
    rollingKeepsSpeed();
    capsuleRestsInGroove();
    cylindersStack();
    rollingBallStops();
    stepHasNoEndlessEvents();
    cubeRestsOnWiderCylinder();
    stackStands();
    bulletStopsAtWall();
}
