// Два быстрых тела навстречу друг другу в основном шаге: после встречи они стоят рядом, а не прошли друг сквозь
// друга. Скорости — от 3 до 80 м/с у каждого, встреча приходится на разные миги кадра и бывает не по центру.
// Допуски записаны до прогона. Сближение гасится: в конце скорость каждого вдоль x не больше четверти начальной
// (у прошедших насквозь она прежняя; у шаров, скользящих друг по другу, остаётся v sin²θ ≈ 0,06 v, у кубов
// со сдвигом — до десятой). При встрече по центру тела в конце не поменялись местами. Ни в одном кадре тела не входят друг в
// друга глубже kOverlapLimit, и у кубов, встретившихся не по центру, тоже: косой удар закручивает их, но закрутка
// не повод входить друг в друга. Энергия не растёт, импульс системы сохраняется.
#include "Check.hpp"

#include "collision/ContactPair.hpp"
#include "world/World.hpp"

#include <algorithm>
#include <cmath>

namespace {
using namespace kp;

constexpr Real kFrame = Real(1) / 60;      // с
constexpr Real kDensity = 1000;            // кг/м³
constexpr Real kCubeHalf = Real(0.1);      // м: куб 0,2 м, как в лестнице скоростей чужих проверок
constexpr Real kBallRadius = Real(0.25);   // м
constexpr Real kStartDistance = 3;         // м: от начала до встречи не меньше стольких метров пути каждого тела
constexpr int kFramesAfter = 60;           // кадров после встречи: за них тела успевают остановиться
constexpr Real kOverlapLimit = Real(0.02); // м
constexpr double kEnergySlack = 1e-4;      // доля начальной энергии: ошибка округления решателя на float
constexpr double kMomentumSlack = 1e-4;    // доля mv каждого тела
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
    return shot.isCube ? Body::box({kCubeHalf, kCubeHalf, kCubeHalf}, kDensity, position)
                       : Body::sphere(kBallRadius, kDensity, position);
}

// Расстояние вдоль x между центрами, когда поверхности только касаются.
Real touchingDistance(const Throw& shot) {
    if (shot.isCube) return 2 * kCubeHalf;
    return std::sqrt(4 * kBallRadius * kBallRadius - shot.offset * shot.offset);
}

// Тела встречаются на доле phase кадра номер front: до встречи каждое проходит speed·dt·(front + phase).
int framesBefore(const Throw& shot) { return int(std::ceil(kStartDistance / (shot.speed * kFrame))); }

World headOnWorld(const Throw& shot, BodyId& left, BodyId& right) {
    World world;
    world.method = StepMethod::Realtime;
    world.gravity = {};

    const Real path = shot.speed * kFrame * (Real(framesBefore(shot)) + shot.phase);
    const Real half = touchingDistance(shot) / 2 + path;
    Body a = makeBody(shot, {-half, 0, 0});
    Body b = makeBody(shot, {half, shot.offset, 0});
    a.friction = b.friction = 0;
    a.linearMomentum = (1 / a.mass.inverseMass) * Vector3{shot.speed, 0, 0};
    b.linearMomentum = (1 / b.mass.inverseMass) * Vector3{-shot.speed, 0, 0};
    left = world.addBody(a);
    right = world.addBody(b);
    return world;
}

double energyOf(const World& world) {
    double energy = 0;
    for (const Body& body : world.bodies())
        energy += 0.5 * double(body.linearMomentum.dot(body.linearVelocity()) +
                               body.angularMomentum.dot(body.angularVelocity()));
    return energy;
}

Outcome fly(const Throw& shot) {
    BodyId left, right;
    World world = headOnWorld(shot, left, right);
    Outcome outcome;
    outcome.energy = energyOf(world);
    outcome.scale = double(world.body(left).linearMomentum.length());

    const int frames = framesBefore(shot) + 1 + kFramesAfter;
    for (int frame = 0; frame < frames; ++frame) {
        world.step(kFrame);
        outcome.deepest = std::max(outcome.deepest, overlapDepth(world.body(left), world.body(right)));
    }
    const Body& a = world.body(left);
    const Body& b = world.body(right);
    outcome.isCrossed = a.position.x > b.position.x;
    outcome.remaining = std::max(std::fabs(double(a.linearVelocity().x)), std::fabs(double(b.linearVelocity().x)));
    outcome.energyGain = energyOf(world) - outcome.energy;
    outcome.momentum = double((a.linearMomentum + b.linearMomentum).length());
    return outcome;
}

void checkThrow(const Throw& shot) {
    const Outcome outcome = fly(shot);
    const char* shape = shot.isCube ? "куб" : "шар";
    const double speed = double(shot.speed), phase = double(shot.phase), offset = double(shot.offset);
    CHECK(outcome.deepest <= kOverlapLimit, "%s %g м/с, фаза %.2f, сдвиг %.3f м: перекрытие %.1f мм", shape,
          speed, phase, offset, 1e3 * double(outcome.deepest));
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

// Шары, неупругий удар без трения; десять мигов встречи в кадре, как у прибора head_on.
void ballsHeadOn() {
    for (const Real speed : {Real(10), Real(20), Real(30), Real(45), Real(60)})
        for (int k = 0; k < 10; ++k)
            for (const Real offset : {Real(0), kBallRadius / 2}) checkThrow({false, speed, Real(0.05 + 0.1 * k), offset});
}

} // namespace

void headOnTests() {
    cubesHeadOn();
    ballsHeadOn();
}
