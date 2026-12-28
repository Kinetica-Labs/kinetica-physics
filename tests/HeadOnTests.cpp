// Быстрые тела, летящие друг в друга и в стену, в основном шаге: они сталкиваются, а не проходят насквозь.
//
// Лоб в лоб: скорости от 3 до 80 м/с у каждого, встреча приходится на разные миги кадра и бывает не по центру.
// Допуски записаны до прогона. Сближение гасится: в конце скорость каждого вдоль x не больше четверти начальной
// (у прошедших насквозь она прежняя; у шаров, скользящих друг по другу, остаётся v sin²θ ≈ 0,06 v, у кубов
// со сдвигом — до десятой). При встрече по центру тела в конце не поменялись местами. Ни в одном кадре тела не
// входят друг в друга глубже kOverlapLimit, и у кубов, встретившихся не по центру, тоже: косой удар закручивает их,
// но закрутка не повод входить друг в друга. Энергия не растёт, импульс системы сохраняется.
//
// Со случайным поворотом: центры сдвинуты вбок до 2,5 см. «Насквозь» — отрезок относительного пути центров между
// двумя кадрами прошёл ближе 0,1 м от их встречи: вписанные шары касаются на 0,2 м, ближе — тела вошли друг в друга
// глубже полуребра. Встречное тело быстрое (та же скорость), медленное (1 м/с) или стоящее. Проходов — 0 из 200.
#include "Check.hpp"
#include "TestWorld.hpp"

#include "body/CompoundBodyBuilder.hpp"
#include "collision/ContactPair.hpp"
#include "collision/PairFinder.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <random>

namespace {
using namespace kp;
using namespace kp::test;

constexpr Real kDensity = 1000;         // кг/м³
constexpr Real kCubeHalf = Real(0.1);   // м: куб 0,2 м, как в лестнице скоростей чужих проверок
constexpr double kEnergySlack = 1e-4;   // доля начальной энергии: ошибка округления решателя на float
constexpr double kMomentumSlack = 1e-4; // доля m v одного тела

Body cube(Vector3 position) { return Body::box({kCubeHalf, kCubeHalf, kCubeHalf}, kDensity, position); }

// То же тело, летящее вдоль x.
Body flying(Body body, Real speed) {
    body.linearMomentum = {speed / body.mass.inverseMass, 0, 0};
    return body;
}

// Мир без тяжести и два тела в нём.
struct Encounter {
    World world = weightless(StepMethod::Realtime);
    BodyId first, second;

    Encounter(const Body& a, const Body& b) : first(world.addBody(a)), second(world.addBody(b)) {}
    const Body& a() const { return world.body(first); }
    const Body& b() const { return world.body(second); }
    Vector3 momentum() const { return a().linearMomentum + b().linearMomentum; }
};

// --- Лоб в лоб, в разные миги кадра ---------------------------------------------------------------

constexpr Real kBallRadius = Real(0.25);   // м
constexpr Real kStartDistance = 3;         // м: от начала до встречи не меньше стольких метров пути каждого тела
constexpr int kFramesAfter = 60;           // кадров после встречи: за них тела успевают остановиться
constexpr Real kOverlapLimit = Real(0.02); // м
constexpr double kStoppedShare = 0.25;     // доля начальной скорости, которая может остаться вдоль x

struct Throw {
    bool isCube;
    Real speed;  // м/с у каждого тела
    Real phase;  // доля кадра, на которой тела встречаются: от 0 до 1
    Real offset; // м: на столько второе тело смещено вбок от первого
};

struct Outcome {
    Real deepest = 0;       // м: наибольшее перекрытие в любой кадр
    bool isCrossed = false; // тела в конце стоят в обратном порядке
    double remaining = 0;   // м/с: наибольшая скорость вдоль x в конце
    double energyGain = 0;  // Дж: энергия в конце минус в начале
    double momentum = 0;    // кг·м/с: |P в конце − P в начале|
    double energy = 0;      // Дж в начале
    double scale = 0;       // кг·м/с: m·v одного тела
};

Body makeBody(const Throw& shot, Vector3 position) {
    return shot.isCube ? cube(position) : Body::sphere(kBallRadius, kDensity, position);
}

// Расстояние вдоль x между центрами, когда поверхности только касаются.
Real touchingDistance(const Throw& shot) {
    if (shot.isCube) return 2 * kCubeHalf;
    return std::sqrt(4 * kBallRadius * kBallRadius - shot.offset * shot.offset);
}

// Тела встречаются на доле phase кадра номер front: до встречи каждое проходит speed·dt·(front + phase).
int framesBefore(const Throw& shot) { return int(std::ceil(kStartDistance / (shot.speed * kFrame))); }

Encounter headOn(const Throw& shot) {
    const Real path = shot.speed * kFrame * (Real(framesBefore(shot)) + shot.phase);
    const Real half = touchingDistance(shot) / 2 + path;
    Body left = flying(makeBody(shot, {-half, 0, 0}), shot.speed);
    Body right = flying(makeBody(shot, {half, shot.offset, 0}), -shot.speed);
    left.friction = right.friction = 0;
    return {left, right};
}

Outcome fly(const Throw& shot) {
    Encounter meeting = headOn(shot);
    Outcome outcome;
    outcome.energy = energyOf(meeting.world);
    outcome.scale = double(meeting.a().linearMomentum.length());

    const int frames = framesBefore(shot) + 1 + kFramesAfter;
    for (int frame = 0; frame < frames; ++frame) {
        meeting.world.step(kFrame);
        outcome.deepest = std::max(outcome.deepest, overlapDepth(meeting.a(), meeting.b()));
    }
    const Body &a = meeting.a(), &b = meeting.b();
    outcome.isCrossed = a.position.x > b.position.x;
    outcome.remaining = std::max(std::fabs(double(a.linearVelocity().x)), std::fabs(double(b.linearVelocity().x)));
    outcome.energyGain = energyOf(meeting.world) - outcome.energy;
    outcome.momentum = double(meeting.momentum().length());
    return outcome;
}

void checkThrow(const Throw& shot) {
    const Outcome outcome = fly(shot);
    const char* shape = shot.isCube ? "куб" : "шар";
    const double speed = double(shot.speed), phase = double(shot.phase), offset = double(shot.offset);
    CHECK(outcome.deepest <= kOverlapLimit, "%s %g м/с, фаза %.2f, сдвиг %.3f м: перекрытие %.1f мм", shape, speed,
          phase, offset, 1e3 * double(outcome.deepest));
    CHECK(outcome.remaining <= kStoppedShare * speed, "%s %g м/с, фаза %.2f, сдвиг %.3f м: после встречи идут %.2f м/с",
          shape, speed, phase, offset, outcome.remaining);
    CHECK(shot.offset != 0 || !outcome.isCrossed, "%s %g м/с, фаза %.2f: тела прошли насквозь", shape, speed, phase);
    CHECK(outcome.energyGain <= kEnergySlack * outcome.energy, "%s %g м/с, фаза %.2f, сдвиг %.3f м: энергия +%g Дж",
          shape, speed, phase, offset, outcome.energyGain);
    CHECK(outcome.momentum <= kMomentumSlack * outcome.scale,
          "%s %g м/с, фаза %.2f, сдвиг %.3f м: импульс системы %g кг·м/с", shape, speed, phase, offset,
          outcome.momentum);
}

// Кубы: лестница скоростей чужих проверок (Jolt LinearCast против LinearCast, Box3D «Bullet vs Stack»).
void cubesHeadOn() {
    for (const Real speed : {Real(3), Real(5), Real(8), Real(12), Real(20), Real(40), Real(80)})
        for (const Real phase : {Real(0.1), Real(0.35), Real(0.6), Real(0.85)})
            for (const Real offset : {Real(0), kCubeHalf / 2}) checkThrow({true, speed, phase, offset});
}

// Шары, неупругий удар без трения; сорок мигов встречи в кадре — по пять на подшаг: среди них есть и миг, когда
// подшаг кончается за миллиметры до удара.
void ballsHeadOn() {
    for (const Real speed : {Real(10), Real(20), Real(30), Real(45), Real(60)})
        for (int k = 0; k < 40; ++k)
            for (const Real offset : {Real(0), kBallRadius / 2})
                checkThrow({false, speed, Real(k) / 40, offset});
}

// Упругий удар двух кубов без поворота и сдвига: скорость разлёта равна скорости сближения.
void elasticHeadOn() {
    for (const double speed : {3.0, 10.0, 30.0, 60.0}) {
        Body left = flying(cube({-1.5, 0, 0}), Real(speed)), right = flying(cube({1.5, 0, 0}), -Real(speed));
        left.restitution = right.restitution = 1;
        Encounter meeting(left, right);
        run(meeting.world, 90);
        const double parting = double((meeting.b().linearVelocity() - meeting.a().linearVelocity()).x);
        CHECK(std::abs(parting / (2 * speed) - 1) < 0.01, "упругий удар кубов %g м/с: разлёт %g м/с при сближении %g",
              speed, parting, 2 * speed);
    }
}

// Куб мимо куба на 0,21 и 0,3 м от линии центров — дальше суммы вписанных шаров: касания нет, импульса нет.
void flyBy() {
    for (const double offset : {0.21, 0.3})
        for (const double speed : {10.0, 60.0}) {
            const Body left = flying(cube({-1.5, 0, 0}), Real(speed));
            const Body right = flying(cube({1.5, Real(offset), 0}), -Real(speed));
            Encounter meeting(left, right);
            run(meeting.world, 60);
            const Body &a = meeting.a(), &b = meeting.b();
            const double change = double((a.linearMomentum - left.linearMomentum).length() +
                                         (b.linearMomentum - right.linearMomentum).length() +
                                         a.angularMomentum.length() + b.angularMomentum.length());
            CHECK(change < 1e-6 * speed / double(left.mass.inverseMass),
                  "мимо на %g м при %g м/с: импульс изменился на %g", offset, speed, change);
        }
}

// --- Со случайным поворотом -----------------------------------------------------------------------

constexpr double kPassDistance = 0.1; // м: ближе этого центры не должны сойтись
constexpr int kThrows = 200;

enum class Shape { Ball, Cube };
struct Pair {
    const char* name;
    Shape first, second;
};

// Равномерные числа из двоичного вывода двигателя, не из распределений стандартной библиотеки: их порядок у
// компиляторов разный, и числа бросков разошлись бы.
class Dice {
public:
    explicit Dice(std::uint64_t seed) : m_engine(seed) {}
    double next() { return double(m_engine() >> 11) / 9007199254740992.0; }

private:
    std::mt19937_64 m_engine;
};

Body skewed(Body body, Dice& dice) {
    const Real x = Real(3 * dice.next());
    const Real y = Real(3 * dice.next());
    const Real z = Real(3 * dice.next());
    body.orientation = Quaternion::fromRotationVector({x, y, z});
    return body;
}

Body makeBody(Shape shape, Vector3 position) {
    return shape == Shape::Ball ? Body::sphere(kCubeHalf, kDensity, position) : cube(position);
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
    const Body a = flying(skewed(makeBody(pair.first, {Real(-gap / 2), 0, 0}), dice), Real(speed));
    const Body b = flying(skewed(makeBody(pair.second, {Real(gap / 2), Real(y), Real(z)}), dice), -Real(partnerSpeed));

    Encounter meeting(a, b);
    const Vector3 startMomentum = meeting.momentum();
    const double scale = speed * std::max(massOf(a), massOf(b));
    const double startEnergy = energyOf(meeting.world);
    double highestEnergy = startEnergy, nearest = gap;
    Vector3 before = b.position - a.position;
    for (int frame = 0; frame < 60; ++frame) {
        meeting.world.step(kFrame);
        const Vector3 now = meeting.b().position - meeting.a().position;
        nearest = std::min(nearest, distanceToSegment(before, now));
        highestEnergy = std::max(highestEnergy, energyOf(meeting.world));
        before = now;
    }
    tally.crossed += nearest < kPassDistance;
    tally.gainedEnergy += highestEnergy > startEnergy * (1 + kEnergySlack);
    tally.lostMomentum += double((meeting.momentum() - startMomentum).length()) > kMomentumSlack * scale;
}

void skewedPairs() {
    const Pair pairs[] = {{"шар-шар", Shape::Ball, Shape::Ball},
                          {"куб-куб", Shape::Cube, Shape::Cube},
                          {"шар-куб", Shape::Ball, Shape::Cube}};
    const struct {
        const char* name;
        double speed;
    } partners[] = {{"быстрое", -1}, {"медленное", 1}, {"стоящее", 0}};
    for (const auto& partner : partners) {
        Dice dice(20261224);
        for (const Pair& pair : pairs)
            for (const double speed : {10.0, 30.0, 60.0, 120.0}) {
                Tally tally;
                const double partnerSpeed = partner.speed < 0 ? speed : partner.speed;
                for (int k = 0; k < kThrows; ++k) throwPair(pair, speed, partnerSpeed, dice, tally);
                CHECK(tally.crossed == 0, "%s %g м/с, %s: насквозь %d из %d", pair.name, speed, partner.name,
                      tally.crossed, kThrows);
                CHECK(tally.gainedEnergy == 0, "%s %g м/с, %s: энергия выросла у %d из %d", pair.name, speed,
                      partner.name, tally.gainedEnergy, kThrows);
                CHECK(tally.lostMomentum == 0, "%s %g м/с, %s: импульс системы изменился у %d из %d", pair.name, speed,
                      partner.name, tally.lostMomentum, kThrows);
            }
    }
}

// Капсула, цилиндр и брусок со случайным поворотом летят в неподвижную стену толщиной 10 см и 1 м. «Насквозь» —
// центр тела оказался за лицевой гранью стены. Тело, закрученное решателем стены (47 рад/с), прежде шло вдоль неё и
// уходило вглубь: касание есть, и проверка пути его пропускала.
Body bullet(int kind, Vector3 position) {
    if (kind == 0) return Body::capsule(Real(0.12), Real(0.06), kDensity, position);
    if (kind == 1) return Body::cylinder(Real(0.08), Real(0.1), kDensity, position);
    return Body::box({Real(0.12), Real(0.06), Real(0.06)}, kDensity, position);
}

bool passesWall(const Body& body, double thick, double speed) {
    Encounter meeting(flying(body, Real(speed)), Body::box({Real(thick), 3, 3}, 0, {Real(thick), 0, 0}));
    double deepest = -9;
    for (int frame = 0; frame < 60 * 4 / int(speed) + 40; ++frame) {
        meeting.world.step(kFrame);
        deepest = std::max(deepest, double(meeting.a().position.x));
    }
    return deepest > 0;
}

void bodyIntoWall() {
    const char* const kinds[] = {"капсула", "цилиндр", "брусок"};
    Dice dice(5);
    for (const double thick : {0.05, 0.5})
        for (const double speed : {5.0, 10.0, 20.0, 30.0})
            for (int kind = 0; kind < 3; ++kind) {
                int crossed = 0;
                for (int k = 0; k < kThrows; ++k) {
                    const Vector3 start{Real(-1 - 2 * dice.next()), 0, 0};
                    crossed += passesWall(skewed(bullet(kind, start), dice), thick, speed);
                }
                CHECK(crossed == 0, "%s в стену %g см, %g м/с: центр за лицевой гранью у %d из 200", kinds[kind],
                      200 * thick, speed, crossed);
            }
}

// Верхнее из трёх вёдер, вставленных друг в друга, тянут за край рывками 2 м/с и отпускают. Стенка 1 см; после двух
// секунд покоя вёдра не глубже 5 мм друг в друге: глубже — стенка прошла сквозь стенку, и вёдра сцепились навсегда.
void bucketsPulledApart() {
    constexpr int kPulled = 3;
    World world = worldOf(StepMethod::Realtime);
    world.addBody(Body::box({20, 1, 20}, 0, {0, -1, 0}));
    for (int k = 0; k < kPulled; ++k)
        world.addBody(CompoundBodyBuilder::bucket(0.15, 0.2, 0.3, 0.01, 800, {0, Real(0.5 * k), 0}));
    run(world, 120);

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
    run(world, 120);

    double deepest = 0;
    for (const ContactPair& pair : PairFinder(world.bodies(), world.gravity).pairs(0)) {
        const Body &a = world.bodies()[size_t(pair.a)], &b = world.bodies()[size_t(pair.b)];
        if (!a.hasInfiniteMass() && !b.hasInfiniteMass() && pair.inContact())
            deepest = std::max(deepest, double(overlapDepth(a.part(pair.partA), b.part(pair.partB))));
    }
    CHECK(deepest <= 0.005, "вёдра сцепились: стенки глубже %.1f мм друг в друге", 1000 * deepest);
}

// Куча падает в ящик, тела кувыркаются: одни кубы или все формы вперемешку. За кадр куб поворачивается на 15–25°, и
// площадка начала кадра к его концу уже не та; а тело, летящее вслед за остановленным, не видит, что то встало. Ни то
// ни другое не должно загонять тела друг в друга: на сантиметр входит редкая пара. Большую кучу решают проходы, малую —
// точный решатель.
void fallingPileStaysApart(int bodyCount, bool isMixed) {
    constexpr int kFrames = 90;
    constexpr double kDeep = 0.01;   // м
    constexpr int kMostDeepPairs = 6; // за всё падение; без повторного поиска касаний их десятки
    std::mt19937 random(11);
    const auto within = [&](double size) { return Real(size * (2 * (random() / 4294967296.0) - 1)); };

    World world;
    world.method = StepMethod::Realtime;
    world.addBody(Body::box({3, 0.5, 3}, 0, {0, -0.5, 0}));
    for (const Real side : {-1.1, 1.1}) {
        world.addBody(Body::box({0.1, 4, 1.2}, 0, {side, 4, 0}));
        world.addBody(Body::box({1.2, 4, 0.1}, 0, {0, 4, side}));
    }
    const std::vector<Vector3> wedge{{-0.12, -0.1, -0.12}, {0.12, -0.1, -0.12}, {0.12, -0.1, 0.12},
                                     {-0.12, -0.1, 0.12},  {-0.08, 0.1, 0},     {0.08, 0.12, 0.03}};
    const size_t firstBody = world.bodies().size();
    for (int i = 0; i < bodyCount; ++i) {
        const Vector3 place{(i % 3 - 1) * 0.6 + within(0.07), 0.35 + (i / 9) * 0.48,
                            (i / 3 % 3 - 1) * 0.6 + within(0.07)};
        const int kind = isMixed ? i % 4 : 0;
        Body body = kind == 0   ? Body::box({0.12, 0.12, 0.12}, 500, place)
                    : kind == 1 ? Body::sphere(0.12, 500, place)
                                : kind == 2 ? Body::capsule(0.1, 0.08, 500, place)
                                : Body::hull(wedge, 500, place);
        body.orientation = Quaternion::fromRotationVector({within(2), within(2), within(2)});
        world.addBody(body);
    }

    int deepPairs = 0;
    for (int frame = 0; frame < kFrames; ++frame) {
        world.step(Real(1) / 60);
        const std::vector<Body>& bodies = world.bodies();
        for (size_t i = firstBody; i < bodies.size(); ++i)
            for (size_t j = 0; j < i; ++j) deepPairs += overlapDepth(bodies[j], bodies[i]) > kDeep;
    }
    std::printf("falling pile,bodies=%d,mixed=%d,deep_pairs=%d\n", bodyCount, isMixed, deepPairs);
    CHECK(deepPairs <= kMostDeepPairs, "тела в падающей куче вошли друг в друга глубже %.0f мм: %d раз",
          1000 * kDeep, deepPairs);
}

} // namespace

void headOnTests() {
    cubesHeadOn();
    ballsHeadOn();
    elasticHeadOn();
    flyBy();
    skewedPairs();
    bodyIntoWall();
    bucketsPulledApart();
    fallingPileStaysApart(63, false);
    fallingPileStaysApart(63, true);
    fallingPileStaysApart(27, true);
}
