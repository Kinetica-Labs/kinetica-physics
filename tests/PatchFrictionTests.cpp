// Трение площадки против точных ответов. Тело лежит плашмя и скользит по полу; площадка — четыре угла его подошвы, и
// каждый угол трётся против своей скорости (закон Кулона). Отсюда следствия, которые здесь проверяются: скользящее
// тело не сворачивает, как бы ни было повёрнуто; крутящееся уезжает дальше некрутящегося; скольжение и вращение
// кончаются вместе. Поймано 24.12.2026: предел силы и предел момента стояли порознь, трение держало крепче
// настоящего, и остаток разбитой стены стоял там, где обязан упасть.
#include "Check.hpp"

#include "world/World.hpp"

#include <cmath>

namespace {
using namespace kp;

constexpr double kGravity = 9.81; // м/с²
constexpr double kPi = 3.14159265358979323846;

// Брусок на полу: половины сторон, м, и трение пары.
struct Slab {
    double halfX, halfY, halfZ;
    double friction;
};

// Плоское движение бруска: место, м, поворот вокруг отвесной оси, рад, и их скорости.
struct Motion {
    double x = 0, z = 0, turn = 0;
    double speedX = 0, speedZ = 0, spin = 0;
};

// Ускорение от трения, м/с² и рад/с².
struct Braking {
    double x, z, spin;
};

// Трение подошвы в осях бруска. Угол i, стоящий в (xᵢ, zᵢ), едет со скоростью (vₓ + ω zᵢ, v_z − ω xᵢ) и трётся против
// неё с силой μ pᵢ. Давление pᵢ по подошве линейно и удерживает брусок от опрокидывания: его середина смещена на
// −h F / N, где h — высота центра масс, F — всё трение, N — вес. Трение и давление зависят друг от друга, поэтому
// находятся по очереди; каждый круг уменьшает ошибку в μ h / halfX раз.
Braking brakingOf(const Slab& slab, double speedX, double speedZ, double spin) {
    constexpr int kMostRounds = 60;
    double forceX = 0, forceZ = 0, torque = 0; // в долях веса: сила и момент, м
    for (int round = 0; round < kMostRounds; ++round) {
        const double centerX = -slab.halfY * forceX;
        const double centerZ = -slab.halfY * forceZ;
        forceX = forceZ = torque = 0;
        for (int corner = 0; corner < 4; ++corner) {
            const double x = corner & 1 ? slab.halfX : -slab.halfX;
            const double z = corner & 2 ? slab.halfZ : -slab.halfZ;
            const double pressure = 0.25 * (1 + centerX * x / (slab.halfX * slab.halfX) +
                                            centerZ * z / (slab.halfZ * slab.halfZ));
            const double cornerX = speedX + spin * z;
            const double cornerZ = speedZ - spin * x;
            const double share = -slab.friction * pressure / std::max(std::hypot(cornerX, cornerZ), 1e-300);
            forceX += share * cornerX;
            forceZ += share * cornerZ;
            torque += share * (z * cornerX - x * cornerZ);
        }
    }
    const double inertia = (slab.halfX * slab.halfX + slab.halfZ * slab.halfZ) / 3; // на единицу массы, м²
    return {kGravity * forceX, kGravity * forceZ, kGravity * torque / inertia};
}

Braking brakingOf(const Slab& slab, const Motion& motion) {
    const double cosine = std::cos(motion.turn);
    const double sine = std::sin(motion.turn);
    const Braking own = brakingOf(slab, cosine * motion.speedX - sine * motion.speedZ,
                                  sine * motion.speedX + cosine * motion.speedZ, motion.spin);
    return {cosine * own.x + sine * own.z, -sine * own.x + cosine * own.z, own.spin};
}

// Точный ответ: где и как повёрнутым брусок остановится. Уравнения движения решаются методом средней точки с шагом
// много мельче шага движка.
Motion exactRest(const Slab& slab, Motion motion) {
    constexpr double kStep = 2e-4; // с
    const double reach = std::hypot(slab.halfX, slab.halfZ);
    const double least = 2 * slab.friction * kGravity * kStep; // скорость, которую трение гасит за два шага
    while (std::hypot(motion.speedX, motion.speedZ, reach * motion.spin) > least) {
        const auto after = [&](const Braking& braking, double time) {
            Motion next = motion;
            next.speedX += time * braking.x;
            next.speedZ += time * braking.z;
            next.spin += time * braking.spin;
            next.x += time * 0.5 * (motion.speedX + next.speedX);
            next.z += time * 0.5 * (motion.speedZ + next.speedZ);
            next.turn += time * 0.5 * (motion.spin + next.spin);
            return next;
        };
        motion = after(brakingOf(slab, after(brakingOf(slab, motion), 0.5 * kStep)), kStep);
    }
    return motion;
}

// Чем считать: способ шага и, для основного шага, решатель островов.
struct Method {
    const char* name;
    StepMethod step;
    int conePoints; // 0 — острова решают проходы по касаниям
};
constexpr Method kMethods[] = {{"точный решатель островов", StepMethod::Realtime, 4096},
                               {"проходы по касаниям", StepMethod::Realtime, 0},
                               {"точный шаг", StepMethod::Exact, 0}};

// Где брусок остановился в движке.
Motion restInEngine(const Method& method, const Slab& slab, const Motion& start) {
    World world;
    world.method = method.step;
    world.settings.conePoints = method.conePoints;
    world.gravity = {0, Real(-kGravity), 0};
    Body floor = Body::box({20, Real(0.5), 20}, 0, {0, Real(-0.5), 0});
    Body brick = Body::box({Real(slab.halfX), Real(slab.halfY), Real(slab.halfZ)}, 1000, {0, Real(slab.halfY), 0});
    floor.friction = brick.friction = Real(slab.friction);
    brick.orientation = Quaternion::fromRotationVector({0, Real(start.turn), 0});
    brick.linearMomentum = (1 / brick.mass.inverseMass) * Vector3{Real(start.speedX), 0, Real(start.speedZ)};
    brick.angularMomentum = {0, Real(start.spin) / brick.mass.inverseInertia.y, 0};
    world.addBody(floor);
    const BodyId id = world.addBody(brick);

    Motion now = start;
    constexpr double kFrame = 1.0 / 60, kMostTime = 4; // с
    for (double time = 0; time < kMostTime; time += kFrame) {
        const Quaternion before = world.body(id).orientation;
        world.step(Real(kFrame));
        const Quaternion change = world.body(id).orientation * before.conjugate();
        now.turn += 2 * std::atan2(double(change.y), double(change.w));
        if (double(world.body(id).linearVelocity().length()) < 1e-6 && std::fabs(now.spin) < 1e-6) break;
        now.spin = double(world.body(id).angularVelocity().y);
    }
    now.x = double(world.body(id).position.x);
    now.z = double(world.body(id).position.z);
    return now;
}

// Ошибка места — в долях точного пути, ошибка поворота — в радианах.
void compareRest(const Slab& slab, const Motion& start, double mostShift, double mostTurn) {
    const Motion exact = exactRest(slab, start);
    const double path = std::hypot(exact.x, exact.z);
    for (const Method& method : kMethods) {
        const Motion rest = restInEngine(method, slab, start);
        const double shift = std::hypot(rest.x - exact.x, rest.z - exact.z) / path;
        const double turn = std::fabs(rest.turn - exact.turn);
        CHECK(shift < mostShift,
              "%s: скорость %.1f м/с, вращение %.0f рад/с, поворот %.0f°: место мимо на %.1f %% пути", method.name,
              std::hypot(start.speedX, start.speedZ), start.spin, start.turn * 180 / kPi, 100 * shift);
        CHECK(turn < mostTurn, "%s: скорость %.1f м/с, вращение %.0f рад/с, поворот %.0f°: повёрнут на %.1f° мимо",
              method.name, std::hypot(start.speedX, start.speedZ), start.spin, start.turn * 180 / kPi,
              turn * 180 / kPi);
    }
}

// Кирпич скользит прямо, как бы ни был повёрнут: все углы едут с одной скоростью, и трение направлено ровно против неё.
// Путь — v² / 2μg.
void slidingBrickGoesStraight() {
    const Slab brick{0.1, 0.1, 0.2, 0.5};
    for (const double degrees : {0.0, 20.0, 45.0, 70.0, 90.0}) {
        Motion start;
        start.turn = degrees * kPi / 180;
        start.speedX = 2;
        compareRest(brick, start, 0.02, 0.02);
    }
}

// Крутящийся куб скользит дальше: трение каждого угла направлено против его собственной скорости, и на торможение
// самого куба остаётся только часть.
void spinningCubeSlidesFurther() {
    const Slab cube{0.05, 0.05, 0.05, 0.2};
    for (const double speed : {0.4, 1.0})
        for (const double spin : {0.0, 5.0, 20.0}) {
            Motion start;
            start.speedX = speed;
            start.spin = spin;
            compareRest(cube, start, 0.05, 0.15);
        }
}

} // namespace

void patchFrictionTests() {
    slidingBrickGoesStraight();
    spinningCubeSlidesFurther();
}
