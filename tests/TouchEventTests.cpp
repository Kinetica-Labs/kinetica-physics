// События касания: каждое начало и каждый конец — ровно один раз, скорость удара — по формуле.
#include "Check.hpp"
#include "TestWorld.hpp"

#include <cmath>
#include <vector>

namespace {
using namespace kp;
using namespace kp::test;

constexpr Real kRadius = Real(0.1); // м

// Записывает всё, о чём сообщил мир.
struct Record : EventListener {
    std::vector<Touch> began;
    int ended = 0;

    void onTouchBegin(World&, const Touch& touch) override { began.push_back(touch); }
    void onTouchEnd(World&, BodyId, BodyId) override { ++ended; }
};

// Убирает шар, упавший на пол — тело 0.
struct Remover : EventListener {
    int removed = 0;
    void onTouchBegin(World& world, const Touch& touch) override {
        removed += world.removeBody(int(touch.a) == 0 ? touch.b : touch.a);
    }
};

Body ballAt(Vector3 position, Real restitution = 0) {
    Body ball = Body::sphere(kRadius, 1000, position);
    ball.restitution = restitution;
    return ball;
}

// Шар падает с высоты h и остаётся лежать: одно касание, v = √(2 g h), дальше тишина — и когда он уснул, тоже.
void landingIsOneEvent(StepMethod method) {
    World world = worldOf(method);
    world.sleeping = true;
    world.sleepSpeed = Real(0.05);
    Record record;
    world.listener = &record;
    const BodyId floor = world.addBody(slab());
    const BodyId ball = world.addBody(ballAt({Real(0.3), kRadius + 1, 0}));
    run(world, 180);

    CHECK(record.began.size() == 1 && record.ended == 0, "%s: начал %d, концов %d вместо 1 и 0", nameOf(method),
          int(record.began.size()), record.ended);
    if (record.began.empty()) return;
    const Touch& touch = record.began[0];
    CHECK(touch.a == floor && touch.b == ball, "%s: коснулись не те тела", nameOf(method));
    CHECK_NEAR(double(touch.speed), std::sqrt(2 * 9.81), 0.03);
    CHECK_NEAR(double(touch.normal.y), 1.0, 1e-6);
    CHECK_NEAR(double(touch.position.x), 0.3, 0.001);
    CHECK_NEAR(double(touch.position.y), 0.0, 0.03);
}

// Прыгучий шар касается пола на миг, внутри кадра. Каждый удар — начало и конец, скорости убывают в e раз.
void everyBounceIsHeard(StepMethod method) {
    World world = worldOf(method);
    Record record;
    world.listener = &record;
    world.addBody(slab());
    world.addBody(ballAt({0, kRadius + 1, 0}, Real(0.8)));
    run(world, 120); // удары в 0,45; 1,17; 1,75 с, четвёртый — в 2,21 с
    CHECK(record.began.size() == 3 && record.ended == 3, "%s: начал %d, концов %d вместо 3 и 3", nameOf(method),
          int(record.began.size()), record.ended);
    double speed = std::sqrt(2 * 9.81);
    for (const Touch& touch : record.began) {
        CHECK_NEAR(double(touch.speed), speed, 0.05);
        speed *= 0.8;
    }
}

// Шар пролетает над самым кубом, не задевая его: касания нет, и скорость прежняя — от какого бы места ни
// начался кадр.
void passingByIsSilent(StepMethod method) {
    constexpr int kStarts = 20;
    for (const Real gap : {Real(0.002), Real(0.01), Real(0.03)})
        for (const Real speed : {Real(3), Real(10), Real(30)})
            for (int start = 0; start < kStarts; ++start) {
                World world = weightless(method);
                Record record;
                world.listener = &record;
                world.addBody(Body::box({kRadius, kRadius, kRadius}, 1000));
                Body ball = ballAt({Real(-0.5) - speed * kFrame * Real(start) / kStarts, 2 * kRadius + gap, 0});
                ball.linearMomentum = Vector3{speed / ball.mass.inverseMass, 0, 0};
                const Vector3 momentum = ball.linearMomentum;
                const BodyId id = world.addBody(ball);
                run(world, int(Real(60) / speed) + 5);
                CHECK(record.began.empty() && (world.body(id).linearMomentum - momentum).length() < 1e-6 * momentum.x,
                      "%s: шар на %.0f м/с в %.0f мм над кубом, начало %d: касаний %d", nameOf(method), double(speed),
                      1000 * double(gap), start, int(record.began.size()));
            }
}

// Подняли или убрали лежащее тело — касание кончилось, один раз.
void leavingIsOneEvent(StepMethod method) {
    for (const bool removes : {false, true}) {
        World world = worldOf(method);
        Record record;
        world.listener = &record;
        world.addBody(slab());
        const BodyId ball = world.addBody(ballAt({0, kRadius, 0}));
        run(world, 30);
        CHECK(record.began.size() == 1 && record.ended == 0, "%s: лежащий шар: начал %d, концов %d", nameOf(method),
              int(record.began.size()), record.ended);
        if (removes) world.removeBody(ball);
        else world.body(ball).position.y += 1;
        run(world, 5);
        CHECK(record.began.size() == 1 && record.ended == 1, "%s, убран %d: начал %d, концов %d", nameOf(method),
              int(removes), int(record.began.size()), record.ended);
    }
}

// Слушателю можно менять мир: шар, упавший на пол, исчезает.
void listenerMayRemoveBodies(StepMethod method) {
    World world = worldOf(method);
    world.addBody(slab());
    for (int i = 0; i < 5; ++i) world.addBody(ballAt({Real(i) - 2, kRadius + Real(0.2), 0}));
    Remover remover;
    world.listener = &remover;
    run(world, 30);
    CHECK(remover.removed == 5, "%s: убрано %d из 5", nameOf(method), remover.removed);
}

// Стопка стоит: пока ничего не движется, касаний столько, сколько граней сложено, и ни одно не мигает.
void standingPileDoesNotFlicker(StepMethod method) {
    World world = worldOf(method);
    Record record;
    world.listener = &record;
    world.addBody(slab());
    for (int i = 0; i < 6; ++i)
        world.addBody(Body::box({kRadius, kRadius, kRadius}, 1000, {0, kRadius * Real(2 * i + 1), 0}));
    run(world, 240);
    CHECK(record.began.size() == 6 && record.ended == 0, "%s: начал %d, концов %d вместо 6 и 0", nameOf(method),
          int(record.began.size()), record.ended);
}

// Слушатель ничего не меняет в движении: мир с ним и без него идёт бит в бит.
void listeningChangesNothing(StepMethod method) {
    World heard = worldOf(method);
    heard.addBody(slab());
    for (int i = 0; i < 4; ++i)
        heard.addBody(ballAt({Real(0.03) * Real(i), Real(0.3) + Real(0.25) * Real(i), 0}, Real(0.5)));
    World silent = heard;
    Record record;
    heard.listener = &record;
    run(heard, 90);
    run(silent, 90);
    for (size_t i = 0; i < heard.bodies().size(); ++i)
        CHECK(heard.bodies()[i].position == silent.bodies()[i].position, "%s: тело %d ушло", nameOf(method), int(i));
}

// Записывает входы в датчики и выходы из них.
struct Gate : EventListener {
    std::vector<BodyId> entered, left;
    int touched = 0;
    void onTouchBegin(World&, const Touch&) override { ++touched; }
    void onSensorEnter(World&, BodyId, BodyId visitor) override { entered.push_back(visitor); }
    void onSensorLeave(World&, BodyId, BodyId visitor) override { left.push_back(visitor); }
};

Body gateAt(Vector3 position, Vector3 half) {
    Body gate = Body::box(half, 0, position);
    gate.filter.isSensor = true;
    return gate;
}

// Шар падает сквозь датчик на пол: один вход, один выход, а путь до бита тот же, что без датчика. Луч датчика не видит.
void sensorNoticesAndDoesNotPush(StepMethod method) {
    World world = worldOf(method);
    world.addBody(slab());
    const BodyId ball = world.addBody(ballAt({0, 2, 0}));
    World plain = world;
    world.addBody(gateAt({0, 1, 0}, {1, Real(0.2), 1}));
    Gate gate;
    world.listener = &gate;
    CHECK_NEAR(double(castRay(world, {{Real(0.5), 3, 0}, {0, -1, 0}}).distance), 3, 1e-6);
    run(world, 25); // за 0,417 с шар прошёл 0,85 м и вошёл: до датчика 0,7 м
    CHECK(gate.entered == std::vector<BodyId>{ball} && gate.left.empty(), "%s: вошло %d, вышло %d вместо 1 и 0",
          nameOf(method), int(gate.entered.size()), int(gate.left.size()));
    run(world, 95), run(plain, 120);
    CHECK(gate.entered.size() == 1 && gate.left == std::vector<BodyId>{ball}, "%s: вошло %d, вышло %d вместо 1 и 1",
          nameOf(method), int(gate.entered.size()), int(gate.left.size()));
    CHECK(gate.touched == 1, "%s: касаний %d, а должно быть одно — с полом", nameOf(method), gate.touched);
    CHECK(world.body(ball).position == plain.body(ball).position, "%s: датчик сдвинул шар", nameOf(method));
}

// Стены, пол и тела с чужой меткой датчику не видны; уснувший внутри — виден и не выходит; убранный — выходит.
void sensorChoosesVisitors(StepMethod method) {
    World world = worldOf(method);
    world.sleeping = true;
    world.addBody(slab());
    Body zone = gateAt({0, Real(0.5), 0}, {1, 1, 1});
    zone.filter.ignores = 0b1;
    world.addBody(zone);
    Body stranger = ballAt({Real(0.5), kRadius, 0});
    stranger.filter.marks = 0b1;
    world.addBody(stranger);
    const BodyId cube = world.addBody(Body::box({kRadius, kRadius, kRadius}, 1000, {0, kRadius, 0}));
    Gate gate;
    world.listener = &gate;
    run(world, 90);
    CHECK(world.asleep(cube), "%s: куб не уснул", nameOf(method));
    CHECK(gate.entered == std::vector<BodyId>{cube} && gate.left.empty(), "%s: вошло %d, вышло %d вместо 1 и 0",
          nameOf(method), int(gate.entered.size()), int(gate.left.size()));
    world.removeBody(cube);
    run(world, 1);
    CHECK(gate.left == std::vector<BodyId>{cube}, "%s: убранный куб из датчика не вышел", nameOf(method));
}

// Быстрое тело (60 м/с, метр за кадр) датчик не останавливает, хотя проверка пути у него включена.
void sensorDoesNotStopFastBody() {
    World world = weightless(StepMethod::Realtime);
    world.addBody(gateAt({2, 0, 0}, {1, 1, 1}));
    Body bullet = ballAt({0, 0, 0});
    bullet.linearMomentum = {60 / bullet.mass.inverseMass, 0, 0};
    const BodyId id = world.addBody(bullet);
    Gate gate;
    world.listener = &gate;
    run(world, 10);
    CHECK_NEAR(double(world.body(id).position.x), 10, 1e-4);
    CHECK(gate.entered.size() == 1 && gate.left.size() == 1, "пуля: вошла %d, вышла %d", int(gate.entered.size()),
          int(gate.left.size()));
}

} // namespace

void touchEventTests() {
    for (const StepMethod method : kStepMethods) {
        landingIsOneEvent(method);
        everyBounceIsHeard(method);
        passingByIsSilent(method);
        leavingIsOneEvent(method);
        listenerMayRemoveBodies(method);
        standingPileDoesNotFlicker(method);
        listeningChangesNothing(method);
    }
    for (const StepMethod method : kStepMethods) sensorNoticesAndDoesNotPush(method), sensorChoosesVisitors(method);
    sensorDoesNotStopFastBody();
}
