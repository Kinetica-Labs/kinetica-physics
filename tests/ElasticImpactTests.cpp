// Упругий удар в основном шаге против школьной механики. Удар длится мгновение, и за это мгновение поверхность
// толкает тело вдоль нормали и трёт его вбок: шар, брошенный вскользь, закручивается. Удар происходит там, где
// тело касается поверхности, а не в начале кадра. Поймано на записях настоящих бросков кубика: удар шёл строго
// вдоль нормали, трение терялось, и расчёт уходил от опыта на 40 % ребра.
#include "Check.hpp"

#include "world/World.hpp"
#include "world/WorldJoints.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

namespace {
using namespace kp;

constexpr Real kFrame = Real(1) / 60; // с
constexpr Real kDensity = 1000;       // кг/м³

// Каждая проверка идёт дважды: острова решает точный решатель и острова решают проходы.
constexpr int kSolvers[] = {4096, 0}; // StepSettings::conePoints

World emptyWorld(int conePoints, Vector3 gravity = {}) {
    World world;
    world.method = StepMethod::Realtime;
    world.settings.conePoints = conePoints;
    world.gravity = gravity;
    return world;
}

// Трение пары — корень из произведения, отскок — наибольший из двух, поэтому оба тела получают одно и то же.
Body withSurface(Body body, Real friction, Real restitution) {
    body.friction = friction;
    body.restitution = restitution;
    return body;
}

Body floorSlab(Real friction, Real restitution) {
    return withSurface(Body::box({5, 0.5, 5}, 0, {0, -0.5, 0}), friction, restitution);
}

void setVelocity(Body& body, Vector3 linear, Vector3 angular = {}) {
    body.linearMomentum = (1 / body.mass.inverseMass) * linear;
    const Vector3 local = body.orientation.rotateInverse(angular);
    const Vector3& inverse = body.mass.inverseInertia;
    body.angularMomentum = body.orientation.rotate({local.x / inverse.x, local.y / inverse.y, local.z / inverse.z});
}

// Энергия движения тела, Дж.
double kineticEnergy(const Body& body) {
    return 0.5 *
           double(body.linearMomentum.dot(body.linearVelocity()) + body.angularMomentum.dot(body.angularVelocity()));
}

// Шар радиусом r летит к полу со скоростью 2 м/с и вбок со скоростью 1 м/с. Удар с восстановлением 0,5 даёт
// импульс опоры 3m. Остановить точку касания может трение 2m/7: столько есть при μ = 0,2, и шар дальше катится,
// v = ωr = 5/7. При μ = 0,05 трения хватает только на 0,15m: v = 0,85 м/с, ωr = 0,15 · 5/2.
void ballPicksUpSpin() {
    struct Case {
        Real friction;
        double sideways, spin;
    };
    constexpr Real kRadius = Real(0.1);
    for (const int conePoints : kSolvers)
        for (const Case& each : {Case{Real(0.2), 5.0 / 7, 5.0 / 7}, Case{Real(0.05), 0.85, 0.375}}) {
            World world = emptyWorld(conePoints);
            world.addBody(floorSlab(each.friction, Real(0.5)));
            Body ball = withSurface(Body::sphere(kRadius, kDensity, {0, Real(0.11), 0}), each.friction, Real(0.5));
            setVelocity(ball, {1, -2, 0});
            const BodyId id = world.addBody(ball);
            world.step(kFrame);
            const Vector3 velocity = world.body(id).linearVelocity();
            const Vector3 spin = world.body(id).angularVelocity();
            CHECK_NEAR(double(velocity.x), each.sideways, 1e-4);
            CHECK_NEAR(double(velocity.y), 1.0, 1e-4);
            CHECK_NEAR(double(-spin.z * kRadius), each.spin, 1e-4);
        }
}

// Пол едет под шаром со скоростью 3 м/с: удар тянет шар за собой. Трения μ · 3m = 0,6m не хватает, чтобы их
// скорости сравнялись, и шар получает его целиком: 0,6 м/с.
void movingFloorDragsTheBall() {
    for (const int conePoints : kSolvers) {
        World world = emptyWorld(conePoints);
        const BodyId floor = world.addBody(floorSlab(Real(0.2), Real(0.5)));
        world.body(floor).drivenVelocity = {3, 0, 0};
        Body ball = withSurface(Body::sphere(Real(0.1), kDensity, {0, Real(0.11), 0}), Real(0.2), Real(0.5));
        setVelocity(ball, {0, -2, 0});
        const BodyId id = world.addBody(ball);
        world.step(kFrame);
        CHECK_NEAR(double(world.body(id).linearVelocity().x), 0.6, 1e-4);
        CHECK_NEAR(double(world.body(id).linearVelocity().y), 1.0, 1e-4);
    }
}

// Куб, упавший плашмя, отскакивает ровно: четыре его угла бьют вместе, и ни один не закручивает куб.
void flatCubeBouncesFlat() {
    for (const int conePoints : kSolvers) {
        World world = emptyWorld(conePoints);
        world.addBody(floorSlab(Real(0.5), Real(0.5)));
        Body cube = Body::box({Real(0.1), Real(0.1), Real(0.1)}, kDensity, {0, Real(0.11), 0});
        cube = withSurface(cube, Real(0.5), Real(0.5));
        setVelocity(cube, {0, -2, 0});
        const BodyId id = world.addBody(cube);
        world.step(kFrame);
        CHECK_NEAR(double(world.body(id).linearVelocity().y), 1.0, 1e-4);
        const double spin = double(world.body(id).angularVelocity().length());
        CHECK(spin < 1e-4, "куб закрутился: %.3g рад/с", spin);
    }
}

// Тело поворачивает у поверхности: до неё 1 см, пройдено за время τ, остаток кадра оно летит обратно. Место
// после кадра обязано быть на отражённом пути — без тяжести и с ней.
void bounceHappensAtTheSurface() {
    constexpr double kGap = 0.01, kSpeed = 2, kRestitution = 0.5, kRadius = 0.1;
    for (const int conePoints : kSolvers)
        for (const double gravity : {0.0, 9.81}) {
            World world = emptyWorld(conePoints, {0, Real(-gravity), 0});
            world.addBody(floorSlab(Real(0.2), Real(kRestitution)));
            Body ball = Body::sphere(Real(kRadius), kDensity, {0, Real(kRadius + kGap), 0});
            ball = withSurface(ball, Real(0.2), Real(kRestitution));
            setVelocity(ball, {0, Real(-kSpeed), 0});
            const BodyId id = world.addBody(ball);
            world.step(kFrame);
            // s = vτ + gτ²/2: устойчивая к нулевой тяжести запись корня.
            const double speedAtFloor = std::sqrt(kSpeed * kSpeed + 2 * gravity * kGap);
            const double meeting = 2 * kGap / (kSpeed + speedAtFloor);
            const double left = double(kFrame) - meeting;
            const double height = kRadius + kRestitution * speedAtFloor * left - 0.5 * gravity * left * left;
            CHECK_NEAR(double(world.body(id).position.y), height, gravity > 0 ? 2e-4 : 1e-6);
        }
}

// Ряд соприкасающихся шаров, крайний получает удар: через кадр едет только последний, остальные стоят на своих
// местах, а ударивший — там, где догнал ряд. В каком порядке шары добавлены в мир, значения не имеет.
void rowPassesTheHit() {
    constexpr int kBalls = 5;
    constexpr Real kRadius = Real(0.05), kGap = Real(0.01), kSpeed = 2;
    for (const int conePoints : kSolvers)
        for (const bool isReversed : {false, true}) {
            World world = emptyWorld(conePoints);
            std::vector<BodyId> row(kBalls);
            for (int k = 0; k < kBalls; ++k) {
                const int place = isReversed ? kBalls - 1 - k : k;
                Body ball = Body::sphere(kRadius, kDensity,
                                         {2 * kRadius * Real(place) - (place == 0 ? kGap : 0), 0, 0});
                ball = withSurface(ball, 0, 1);
                if (place == 0) setVelocity(ball, {kSpeed, 0, 0});
                row[size_t(place)] = world.addBody(ball);
            }
            world.step(kFrame);
            for (int place = 0; place < kBalls; ++place) {
                const bool isLast = place == kBalls - 1;
                const double flown = isLast ? double(kSpeed) * double(kFrame) - double(kGap) : 0;
                const Body& ball = world.body(row[size_t(place)]);
                CHECK_NEAR(double(ball.position.x), 2 * double(kRadius) * place + flown, 1e-6);
                CHECK_NEAR(double(ball.linearVelocity().x), isLast ? double(kSpeed) : 0.0, 1e-4);
            }
        }
}

// Маятник Ньютона: отлетает один крайний шар, в какой бы миг кадра ни пришёлся удар и спят ли соседи. Толчок первого
// шара сдвигает этот миг: сто толчков проходят весь кадр.
World cradle(Real push) { // м/с
    constexpr Real kRadius = Real(0.1), kLength = 1, kGap = Real(5e-4); // м
    World world;
    const BodyId beam = world.addBody(Body::box({1, Real(0.02), Real(0.02)}, 0, {0, kLength, 0}));
    for (int i = 0; i < 5; ++i) {
        const Vector3 pivot{(2 * kRadius + kGap) * Real(i), kLength, 0};
        const Vector3 tilted{-kLength / 2, -kLength * kp::sqrt(Real(0.75)), 0}; // 30° от отвеса
        const Vector3 thread = i == 0 ? tilted : Vector3{0, -kLength, 0};
        Body ball = withSurface(Body::sphere(kRadius, 7800, pivot + thread), 0, 1);
        if (i == 0) setVelocity(ball, {push, 0, 0});
        addBallJoint(world, beam, world.addBody(ball), pivot);
    }
    return world;
}

void cradleReleasesOneBall(StepMethod method, bool sleeping, int moment) {
    constexpr int kFrames = 39; // удар приходится на 30-й, последний шар ещё летит вверх
    World world = cradle(Real(0.0017) * Real(moment));
    world.method = method;
    world.sleeping = sleeping;
    world.sleepTime = Real(0.1);
    const auto speedOf = [&](int ball) { return double(world.body(BodyId(ball)).linearVelocity().length()); };
    double arriving = 0; // м/с: скорость первого шара перед ударом
    for (int frame = 0; frame < kFrames; ++frame) {
        world.step(kFrame);
        arriving = std::max(arriving, speedOf(1));
    }
    for (int ball = 1; ball < 5; ++ball)
        CHECK(speedOf(ball) < 0.1, "шаг %d, сон %d, миг %d: шар %d летит", int(method), sleeping, moment, ball);
    CHECK(speedOf(5) > 0.8 * arriving, "шаг %d, сон %d, миг %d: последний шар получил %.3f из %.3f м/с", int(method),
          sleeping, moment, speedOf(5), arriving);
}

void cradleWorksAtAnyMoment() {
    for (const StepMethod method : {StepMethod::Exact, StepMethod::Realtime})
        for (const bool sleeping : {false, true})
            for (int moment = 0; moment < 100; ++moment) cradleReleasesOneBall(method, sleeping, moment);
}

// Мяч падает на стопку неупругих ящиков. Её держит пол, отойти ящикам некуда, и мяч отскакивает, как от пола, —
// легче он ящика, такой же или тяжелее.
void standingCratesReturnTheBall() {
    constexpr Real kHalf = Real(0.25), kRadius = Real(0.2), kGap = Real(0.01), kSpeed = 4, kRestitution = Real(0.8);
    constexpr Real kGravity = Real(9.81);
    for (const int conePoints : kSolvers)
        for (const int crates : {1, 3, 10})
            for (const Real massRatio : {Real(0.1), Real(1), Real(10)}) {
                World world = emptyWorld(conePoints, {0, -kGravity, 0});
                world.addBody(floorSlab(Real(0.5), 0));
                for (int k = 0; k < crates; ++k)
                    world.addBody(Body::box({kHalf, kHalf, kHalf}, 100, {0, kHalf + 2 * kHalf * Real(k), 0}));
                for (int frame = 0; frame < 30; ++frame) world.step(kFrame);

                const Vector3 place{Real(0.03), 2 * kHalf * Real(crates) + kRadius + kGap, Real(0.02)};
                const Real crateMass = 1 / world.bodies().back().mass.inverseMass;
                const Real unitMass = 1 / Body::sphere(kRadius, 1, place).mass.inverseMass;
                Body ball = Body::sphere(kRadius, massRatio * crateMass / unitMass, place);
                ball = withSurface(ball, Real(0.5), kRestitution);
                setVelocity(ball, {0, -kSpeed, 0});
                const BodyId id = world.addBody(ball);
                world.step(kFrame);

                const double speedAtCrate = std::sqrt(double(kSpeed * kSpeed + 2 * kGravity * kGap));
                const double left = double(kFrame) - 2 * double(kGap) / (double(kSpeed) + speedAtCrate);
                const double expected = double(kRestitution) * speedAtCrate - double(kGravity) * left;
                CHECK_NEAR(double(world.body(id).linearVelocity().y), expected, 0.01 * expected);
            }
}

// Доска плашмя падает на две стойки. Обе бьют в один миг, и доска отскакивает ровно, а не закручивается от той,
// что стоит в списке раньше.
void plankBouncesOffTwoPosts() {
    for (const int conePoints : kSolvers) {
        World world = emptyWorld(conePoints);
        for (const Real side : {Real(-1), Real(1)})
            world.addBody(withSurface(Body::box({Real(0.1), Real(0.5), Real(0.2)}, 0, {side, Real(-0.5), 0}), 1, 1));
        Body plank = withSurface(Body::box({Real(1.2), Real(0.05), Real(0.1)}, 500, {0, Real(0.06), 0}), 1, 1);
        setVelocity(plank, {0, -3, 0});
        const BodyId id = world.addBody(plank);
        world.step(kFrame);
        CHECK_NEAR(double(world.body(id).linearVelocity().y), 3.0, 1e-3);
        const double spin = double(world.body(id).angularVelocity().length());
        CHECK(spin < 1e-3, "доска закрутилась: %.3g рад/с", spin);
    }
}

// Куб, стоящий на угле: ось от центра к углу смотрит вниз с точностью до наклона tilt, рад.
Quaternion standingOnCorner(Vector3 tilt) {
    const Vector3 corner = (1 / kp::sqrt(Real(3))) * Vector3{-1, -1, -1};
    const Vector3 down{0, -1, 0};
    const Vector3 axis = corner.cross(down);
    const Real angle = kp::atan2(axis.length(), corner.dot(down));
    const Quaternion upright = Quaternion::fromRotationVector((angle / axis.length()) * axis);
    return (Quaternion::fromRotationVector(tilt) * upright).unit();
}

// Куб бьёт пол углом. Что бы ни было трение, удар — это один импульс J в точке касания: он меняет вращение на
// r × J, точка касания отскакивает со скоростью −e от прежней, J лежит в конусе трения, а если он не на краю
// конуса, точка больше не скользит.
void cornerObeysTheLaw() {
    std::mt19937 random(20261224);
    std::uniform_real_distribution<double> unit(-1, 1);
    const auto within = [&](double size) {
        return Vector3{Real(size * unit(random)), Real(size * unit(random)), Real(size * unit(random))};
    };
    constexpr Real kHalf = Real(0.1), kGap = Real(0.01), kRestitution = Real(0.4);
    const Real toCorner = kp::sqrt(Real(3)) * kHalf;
    for (const int conePoints : kSolvers)
        for (int round = 0; round < 200; ++round) {
            const Real friction = Real(0.05 + 0.45 * std::fabs(unit(random)));
            World world = emptyWorld(conePoints);
            world.addBody(floorSlab(friction, kRestitution));
            Body cube = withSurface(Body::box({kHalf, kHalf, kHalf}, kDensity), friction, kRestitution);
            cube.orientation = standingOnCorner(within(0.1));
            const Vector3 corner{-kHalf, -kHalf, -kHalf};
            cube.position = {0, kGap - cube.orientation.rotate(corner).y, 0};
            setVelocity(cube, Vector3{0, -3, 0} + within(1), within(3));
            const BodyId id = world.addBody(cube);

            // Момент встречи: высота угла в полёте убывает, и ноль у неё в кадре один.
            const Vector3 velocityBefore = cube.linearVelocity();
            const Vector3 spinBefore = cube.angularVelocity();
            const auto armAt = [&](Real time) {
                return (Quaternion::fromRotationVector(time * spinBefore) * cube.orientation).rotate(corner);
            };
            Real early = 0, late = kFrame;
            for (int halving = 0; halving < 50; ++halving) {
                const Real middle = Real(0.5) * (early + late);
                const Real height = cube.position.y + middle * velocityBefore.y + armAt(middle).y;
                (height > 0 ? early : late) = middle;
            }
            const Vector3 arm = armAt(early);

            world.step(kFrame);
            const Body& after = world.body(id);
            const Vector3 impulse = after.linearMomentum - cube.linearMomentum;
            const Vector3 twist = after.angularMomentum - cube.angularMomentum - arm.cross(impulse);
            const Vector3 pointBefore = velocityBefore + spinBefore.cross(arm);
            const Vector3 pointAfter = after.linearVelocity() + after.angularVelocity().cross(arm);
            const double sideways = std::hypot(double(impulse.x), double(impulse.z));
            const double limit = double(friction * impulse.y);
            const double slip = std::hypot(double(pointAfter.x), double(pointAfter.z));
            const double scale = double(impulse.length());
            CHECK(double(twist.length()) < 1e-4 * scale * double(toCorner), "момент удара не r × J: %.3g",
                  double(twist.length()) / (scale * double(toCorner)));
            CHECK_NEAR(double(pointAfter.y), -double(kRestitution * pointBefore.y), 2e-3);
            CHECK(sideways <= limit * (1 + 1e-3), "трение удара %.4g больше предела %.4g", sideways, limit);
            CHECK(sideways > limit * (1 - 1e-3) || slip < 2e-3, "точка скользит %.3g м/с, а трения взято %.3g предела",
                  slip, sideways / limit);
        }
}

// Самый трудный случай для энергии: полный отскок и большое трение. Бросок куба на пол и рой из 27 кубов,
// летящих к общему центру, не имеют права разогнаться.
void bounceNeverAddsEnergy() {
    std::mt19937 random(5);
    std::uniform_real_distribution<double> unit(-1, 1);
    const auto within = [&](double size) {
        return Vector3{Real(size * unit(random)), Real(size * unit(random)), Real(size * unit(random))};
    };
    const auto tumblingCube = [&](Vector3 position) {
        Body cube = withSurface(Body::box({Real(0.1), Real(0.06), Real(0.15)}, kDensity, position), 1, 1);
        cube.orientation = Quaternion::fromRotationVector(within(3));
        return cube;
    };
    double worst = 0;
    for (int round = 0; round < 1000; ++round) {
        World world = emptyWorld(kSolvers[round % 2]);
        world.addBody(floorSlab(1, 1));
        Body cube = tumblingCube({0, Real(0.21), 0});
        setVelocity(cube, Vector3{0, -4, 0} + within(3), within(10));
        const BodyId id = world.addBody(cube);
        double before = kineticEnergy(world.body(id));
        for (int frame = 0; frame < 6; ++frame) {
            world.step(kFrame);
            const double now = kineticEnergy(world.body(id));
            worst = std::max(worst, now / before - 1);
            before = now;
        }
    }
    CHECK(worst < 2e-3, "отскок от пола прибавил %.3g энергии", worst);

    for (const int conePoints : kSolvers) {
        World world = emptyWorld(conePoints);
        for (int place = 0; place < 27; ++place) {
            const Vector3 position{Real(0.4) * Real(place % 3 - 1), Real(0.4) * Real(place / 3 % 3 - 1),
                                   Real(0.4) * Real(place / 9 - 1)};
            Body cube = tumblingCube(position);
            setVelocity(cube, Real(-6) * position + within(1), within(5));
            world.addBody(cube);
        }
        const auto total = [&] {
            double sum = 0;
            for (const Body& body : world.bodies()) sum += kineticEnergy(body);
            return sum;
        };
        double before = total();
        for (int frame = 0; frame < 60; ++frame) {
            world.step(kFrame);
            const double now = total();
            CHECK(now < before * (1 + 2e-3), "кадр %d: рой прибавил %.3g энергии", frame, now / before - 1);
            before = now;
        }
    }
}

// Дождь упругих ящиков и шаров: слой падает на слой, и удар идёт через стопки. Взятая вместе с тяжестью энергия
// расти не может.
void elasticRainOnlyLosesEnergy() {
    std::mt19937 random(11);
    std::uniform_real_distribution<double> unit(-1, 1);
    for (const int conePoints : kSolvers)
        for (const double restitution : {0.5, 1.0}) {
            World world = emptyWorld(conePoints, {0, Real(-9.81), 0});
            world.addBody(floorSlab(Real(0.6), 0));
            for (int i = 0; i < 100; ++i) {
                const Real across = Real(0.6) * Real(i % 5 - 2) + Real(0.02 * unit(random));
                const Real along = Real(0.6) * Real(i / 5 % 5 - 2) + Real(0.02 * unit(random));
                const Vector3 place{across, Real(0.5) + Real(0.6) * Real(i / 25), along};
                const Body body = i % 2 ? Body::sphere(Real(0.2), 500, place)
                                        : Body::box({Real(0.2), Real(0.2), Real(0.2)}, 500, place);
                world.addBody(withSurface(body, Real(0.6), i % 3 ? Real(restitution) : Real(0)));
            }
            const auto total = [&] {
                double sum = 0;
                for (const Body& body : world.bodies())
                    if (body.mass.inverseMass > 0)
                        sum += kineticEnergy(body) + 9.81 * double(body.position.y / body.mass.inverseMass);
                return sum;
            };
            double before = total();
            for (int frame = 0; frame < 90; ++frame) {
                world.step(kFrame);
                const double now = total();
                CHECK(now < before * (1 + 1e-3), "кадр %d: дождь прибавил %.3g энергии", frame, now / before - 1);
                before = now;
            }
        }
}

} // namespace

void elasticImpactTests() {
    ballPicksUpSpin();
    movingFloorDragsTheBall();
    flatCubeBouncesFlat();
    bounceHappensAtTheSurface();
    rowPassesTheHit();
    cradleWorksAtAnyMoment();
    standingCratesReturnTheBall();
    plankBouncesOffTwoPosts();
    cornerObeysTheLaw();
    bounceNeverAddsEnergy();
    elasticRainOnlyLosesEnergy();
}
