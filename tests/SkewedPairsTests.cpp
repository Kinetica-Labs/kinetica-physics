// Два быстрых тела навстречу друг другу, каждое со случайным поворотом, с центрами, сдвинутыми вбок до 2,5 см.
// «Насквозь» — отрезок относительного пути центров между двумя кадрами прошёл ближе 0,1 м от их встречи: вписанные
// шары касаются на 0,2 м, ближе — тела вошли друг в друга глубже полуребра. Так считает независимый прибор
// (pass.cpp координатора), и числа бросков те же: генератор и порядок бросков его, зерно 20261224.
// Встречное тело быстрое (та же скорость), медленное (1 м/с) или стоящее. Допуски записаны до прогона: проходов
// 0 из 200 на каждой паре, скорости и встречном теле, энергия не растёт больше чем на 1e-4 начальной, импульс
// системы сохраняется до 1e-4 от m·v большего тела. Упругий удар по центру разлетается со скоростью сближения
// с точностью 1 %; мимо, дальше суммы вписанных шаров, тела идут как шли, до 1e-6.
#include "Check.hpp"

#include "body/CompoundBodyBuilder.hpp"
#include "collision/PairFinder.hpp"
#include "world/World.hpp"
#include "world/WorldJoints.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>

namespace {
using namespace kp;

constexpr Real kFrame = Real(1) / 60;  // с
constexpr Real kHalf = Real(0.1);      // м: полуребро куба и радиус шара
constexpr Real kDensity = 1000;        // кг/м³
constexpr double kPassDistance = 0.1;  // м: ближе этого центры не должны сойтись
constexpr double kEnergySlack = 1e-4;  // доля начальной энергии: ошибка округления решателя на float
constexpr double kMomentumSlack = 1e-4;
constexpr int kThrows = 200;
constexpr int kFrames = 60;
constexpr std::uint64_t kSeed = 20261224;

enum class Shape { Ball, Cube };
struct Pair {
    const char* name;
    Shape first, second;
};

// Равномерные числа из двоичного вывода двигателя, не из распределений стандартной библиотеки: их порядок у
// компиляторов разный, и числа бросков разошлись бы.
class Dice {
public:
    double next() { return double(m_engine() >> 11) / 9007199254740992.0; }

private:
    std::mt19937_64 m_engine{kSeed};
};

Body skewedBody(Shape shape, Vector3 position, Dice& dice) {
    Body body = shape == Shape::Ball ? Body::sphere(kHalf, kDensity, position)
                                     : Body::box({kHalf, kHalf, kHalf}, kDensity, position);
    const Real x = Real(3 * dice.next());
    const Real y = Real(3 * dice.next());
    const Real z = Real(3 * dice.next());
    body.orientation = Quaternion::fromRotationVector({x, y, z});
    return body;
}

double energyOf(const World& world) {
    double energy = 0;
    for (const Body& body : world.bodies())
        energy += 0.5 * double(body.linearMomentum.dot(body.linearVelocity()) +
                               body.angularMomentum.dot(body.angularVelocity()));
    return energy;
}

struct Tally {
    int crossed = 0;      // бросков, где тела прошли друг в друга
    int gainedEnergy = 0; // бросков, где энергия выросла больше допуска
    int lostMomentum = 0; // бросков, где импульс системы изменился больше допуска
};

// Расстояние от начала до отрезка from → to, м.
double distanceToSegment(Vector3 from, Vector3 to) {
    const Vector3 along = to - from;
    const double square = double(along.dot(along));
    const double t = square > 0 ? std::min(1.0, std::max(0.0, -double(from.dot(along)) / square)) : 0;
    return double((from + Real(t) * along).length());
}

void throwPair(const Pair& pair, double speed, double partnerSpeed, Dice& dice, Tally& tally) {
    const double gap = 2 + 4 * dice.next();
    const double y = 0.05 * (dice.next() - 0.5);
    const double z = 0.05 * (dice.next() - 0.5);
    Body a = skewedBody(pair.first, {Real(-gap / 2), 0, 0}, dice);
    Body b = skewedBody(pair.second, {Real(gap / 2), Real(y), Real(z)}, dice);
    a.linearMomentum = {Real(speed) / a.mass.inverseMass, 0, 0};
    b.linearMomentum = {-Real(partnerSpeed) / b.mass.inverseMass, 0, 0};

    World world;
    world.method = StepMethod::Realtime;
    world.gravity = {};
    const Vector3 startMomentum = a.linearMomentum + b.linearMomentum;
    const double scale = speed * double(std::max(1 / a.mass.inverseMass, 1 / b.mass.inverseMass));
    const BodyId first = world.addBody(a);
    const BodyId second = world.addBody(b);
    const double startEnergy = energyOf(world);
    double highestEnergy = startEnergy, nearest = gap;
    Vector3 before = world.body(second).position - world.body(first).position;
    for (int frame = 0; frame < kFrames; ++frame) {
        world.step(kFrame);
        const Vector3 now = world.body(second).position - world.body(first).position;
        nearest = std::min(nearest, distanceToSegment(before, now));
        highestEnergy = std::max(highestEnergy, energyOf(world));
        before = now;
    }
    const Vector3 momentum = world.body(first).linearMomentum + world.body(second).linearMomentum;
    tally.crossed += nearest < kPassDistance;
    tally.gainedEnergy += highestEnergy > startEnergy * (1 + kEnergySlack);
    tally.lostMomentum += double((momentum - startMomentum).length()) > kMomentumSlack * scale;
}

// Верхнее из трёх вёдер, вставленных друг в друга, тянут за край рывками 2 м/с и отпускают. Стенка 1 см; после двух
// секунд покоя вёдра не глубже 5 мм друг в друге: глубже — стенка прошла сквозь стенку, и вёдра сцепились навсегда.
void bucketsPulledApart() {
    constexpr int kPulled = 3;
    World world;
    world.method = StepMethod::Realtime;
    world.gravity = {0, Real(-9.81), 0};
    world.addBody(Body::box({20, 1, 20}, 0, {0, -1, 0}));
    for (int k = 0; k < kPulled; ++k)
        world.addBody(CompoundBodyBuilder::bucket(0.15, 0.2, 0.3, 0.01, 800, {0, Real(0.5 * k), 0}));
    for (int f = 0; f < 120; ++f) world.step(kFrame);

    const Vector3 grip = world.bodies()[kPulled].position + Vector3{Real(0.19), Real(0.13), 0};
    const Real stiffness = 2500 / world.bodies()[kPulled].mass.inverseMass; // 1/с² × кг: частота 8 Гц
    const Real damping = 100 / world.bodies()[kPulled].mass.inverseMass;
    TetherJoint& hand = addTether(world, BodyId(0), grip, BodyId(kPulled), grip, stiffness, damping);
    Vector3 from;
    for (const Vector3 to : {Vector3{-0.5, 0.3, 0.4}, {0.6, 0.1, -0.5}, {-0.6, 0.4, -0.3}, {0.2, 0.2, 0.8}}) {
        const int frames = int(double((to - from).length()) / 2 * 60);
        for (int f = 1; f <= frames; ++f) {
            hand.anchorA = world.bodies()[0].pose().localPoint(grip + from + (Real(f) / Real(frames)) * (to - from));
            world.step(kFrame);
        }
        from = to;
    }
    hand.stiffness = hand.damping = 0;
    for (int f = 0; f < 120; ++f) world.step(kFrame);

    double deepest = 0;
    for (const ContactPair& pair : PairFinder(world.bodies(), world.gravity).pairs(0)) {
        const Body &a = world.bodies()[size_t(pair.a)], &b = world.bodies()[size_t(pair.b)];
        if (!a.isStatic() && !b.isStatic() && pair.inContact())
            deepest = std::max(deepest, double(overlapDepth(a.part(pair.partA), b.part(pair.partB))));
    }
    CHECK(deepest <= 0.005, "вёдра сцепились: стенки глубже %.1f мм друг в друге", 1000 * deepest);
}

} // namespace

// Упругий удар двух кубов лоб в лоб без поворота и сдвига: скорость разлёта равна скорости сближения.
void elasticHeadOn() {
    for (const double speed : {3.0, 10.0, 30.0, 60.0}) {
        Body a = Body::box({kHalf, kHalf, kHalf}, kDensity, {-1.5, 0, 0});
        Body b = Body::box({kHalf, kHalf, kHalf}, kDensity, {1.5, 0, 0});
        a.restitution = b.restitution = 1;
        a.linearMomentum = {Real(speed) / a.mass.inverseMass, 0, 0};
        b.linearMomentum = {-Real(speed) / b.mass.inverseMass, 0, 0};
        World world;
        world.method = StepMethod::Realtime;
        world.gravity = {};
        const BodyId first = world.addBody(a);
        const BodyId second = world.addBody(b);
        for (int frame = 0; frame < 90; ++frame) world.step(kFrame);
        const double parting = double((world.body(second).linearVelocity() - world.body(first).linearVelocity()).x);
        CHECK(std::abs(parting / (2 * speed) - 1) < 0.01, "упругий удар кубов %g м/с: разлёт %g м/с при сближении %g", speed,
              parting, 2 * speed);
    }
}

// Куб мимо куба на 0,21 и 0,3 м от линии центров — дальше суммы вписанных шаров: касания нет, импульса нет.
void flyBy() {
    for (const double offset : {0.21, 0.3})
        for (const double speed : {10.0, 60.0}) {
            Body a = Body::box({kHalf, kHalf, kHalf}, kDensity, {-1.5, 0, 0});
            Body b = Body::box({kHalf, kHalf, kHalf}, kDensity, {1.5, Real(offset), 0});
            a.linearMomentum = {Real(speed) / a.mass.inverseMass, 0, 0};
            b.linearMomentum = {-Real(speed) / b.mass.inverseMass, 0, 0};
            World world;
            world.method = StepMethod::Realtime;
            world.gravity = {};
            const BodyId first = world.addBody(a);
            const BodyId second = world.addBody(b);
            for (int frame = 0; frame < 60; ++frame) world.step(kFrame);
            const double change = double((world.body(first).linearMomentum - a.linearMomentum).length() +
                                         (world.body(second).linearMomentum - b.linearMomentum).length() +
                                         world.body(first).angularMomentum.length() + world.body(second).angularMomentum.length());
            CHECK(change < 1e-6 * speed / double(a.mass.inverseMass), "мимо на %g м при %g м/с: импульс изменился на %g", offset,
                  speed, change);
        }
}

// Капсула, цилиндр и брусок со случайным поворотом летят в неподвижную стену толщиной 10 см и 1 м; зерно 5, броски те же, что у
// прибора capwall координатора. «Насквозь» — центр тела оказался за лицевой гранью стены. Тело, закрученное решателем у самой
// стены (47 рад/с), прежде шло вдоль неё и уходило вглубь: касание есть, и проверка пути его пропускала.
void bodyIntoWall() {
    const char* const kinds[] = {"капсула", "цилиндр", "брусок"};
    std::mt19937_64 engine{5};
    const auto next = [&] { return double(engine() >> 11) / 9007199254740992.0; };
    for (const double thick : {0.05, 0.5})
        for (const double speed : {5.0, 10.0, 20.0, 30.0})
            for (int kind = 0; kind < 3; ++kind) {
                int crossed = 0;
                for (int k = 0; k < 200; ++k) {
                    const Vector3 start{Real(-1 - 2 * next()), 0, 0};
                    Body body = kind == 0   ? Body::capsule(Real(0.12), Real(0.06), kDensity, start)
                                : kind == 1 ? Body::cylinder(Real(0.08), Real(0.1), kDensity, start)
                                            : Body::box({Real(0.12), Real(0.06), Real(0.06)}, kDensity, start);
                    const Real x = Real(3 * next());
                    const Real y = Real(3 * next());
                    const Real z = Real(3 * next());
                    body.orientation = Quaternion::fromRotationVector({x, y, z});
                    body.linearMomentum = {Real(speed) / body.mass.inverseMass, 0, 0};
                    World world;
                    world.method = StepMethod::Realtime;
                    world.gravity = {};
                    const BodyId flier = world.addBody(body);
                    world.addBody(Body::box({Real(thick), 3, 3}, 0, {Real(thick), 0, 0}));
                    double deepest = -9;
                    for (int frame = 0; frame < 60 * 4 / int(speed) + 40; ++frame) {
                        world.step(kFrame);
                        deepest = std::max(deepest, double(world.body(flier).position.x));
                    }
                    crossed += deepest > 0;
                }
                CHECK(crossed == 0, "%s в стену %g см, %g м/с: центр за лицевой гранью у %d из 200", kinds[kind], 200 * thick,
                      speed, crossed);
            }
}

void skewedPairsTests() {
    const Pair pairs[] = {{"шар-шар", Shape::Ball, Shape::Ball},
                          {"куб-куб", Shape::Cube, Shape::Cube},
                          {"шар-куб", Shape::Ball, Shape::Cube}};
    const struct { const char* name; double speed; } partners[] = {{"быстрое", -1}, {"медленное", 1}, {"стоящее", 0}};
    for (const auto& partner : partners) {
        Dice dice;
        for (const Pair& pair : pairs)
            for (const double speed : {10.0, 30.0, 60.0, 120.0}) {
                Tally tally;
                const double partnerSpeed = partner.speed < 0 ? speed : partner.speed;
                for (int k = 0; k < kThrows; ++k) throwPair(pair, speed, partnerSpeed, dice, tally);
                CHECK(tally.crossed == 0, "%s %g м/с, %s: насквозь %d из %d", pair.name, speed, partner.name, tally.crossed,
                      kThrows);
                CHECK(tally.gainedEnergy == 0, "%s %g м/с, %s: энергия выросла у %d из %d", pair.name, speed, partner.name,
                      tally.gainedEnergy, kThrows);
                CHECK(tally.lostMomentum == 0, "%s %g м/с, %s: импульс системы изменился у %d из %d", pair.name, speed,
                      partner.name, tally.lostMomentum, kThrows);
            }
    }
    elasticHeadOn();
    flyBy();
    bodyIntoWall();
    bucketsPulledApart();
}
