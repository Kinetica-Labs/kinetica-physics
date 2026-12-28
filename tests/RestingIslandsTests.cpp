// Сон в основном шаге: тихий остров стоит до бита и держит свои импульсы; будит его всё, что меняет ответ, — в том же
// кадре, до решения.
#include "Check.hpp"
#include "TestWorld.hpp"

#include "world/World.hpp"
#include "world/WorldJoints.hpp"

#include <cstring>
#include <functional>

namespace {
using namespace kp;
using namespace kp::test;

constexpr int kLull = 40; // кадров: за столько тихий остров обязан уснуть

World sleepy(Vector3 gravity = {0, Real(-9.81), 0}) {
    World world;
    world.method = StepMethod::Realtime, world.sleeping = true;
    world.sleepSpeed = Real(0.05), world.sleepTime = Real(0.5), world.gravity = gravity;
    return world;
}

World sleepyExact() {
    World world;
    world.sleeping = true;
    return world;
}

// Кубы по 20 см стопкой на полу.
World stack(int count) {
    World world = sleepy();
    world.addBody(slab());
    for (int i = 0; i < count; ++i) world.addBody(Body::box({0.1, 0.1, 0.1}, 1000, {0, Real(0.1) + Real(0.2) * i, 0}));
    return world;
}

double fastest(const World& world) {
    double speed = 0;
    for (const Body& body : world.bodies())
        speed = std::max(
            speed, double(body.linearVelocity().length() + body.boundingRadius() * body.angularVelocity().length()));
    return speed;
}

bool samePose(const Body& a, const Body& b) {
    return !std::memcmp(&a.position, &b.position, sizeof a.position) &&
           !std::memcmp(&a.orientation, &b.orientation, sizeof a.orientation);
}

// Стопка, которую чуть качнуло, засыпает не раньше sleepTime, и дальше позы её те же до бита, а масса — при ней.
void stackSleeps() {
    World world = stack(5);
    world.body(BodyId(5)).linearMomentum = {0.1, 0, 0};
    run(world, 20);
    CHECK(world.report().asleep == 0, "стопка уснула раньше времени: спит %d", world.report().asleep);
    run(world, 60);
    CHECK(world.report().asleep == 5, "в тихой стопке спит %d из 5", world.report().asleep);
    const World before = world;
    run(world, 100);
    for (size_t i = 1; i <= 5; ++i)
        CHECK(samePose(before.bodies()[i], world.bodies()[i]), "спящий куб %d сдвинулся", int(i));
    CHECK_NEAR(1 / double(world.mass(BodyId(5)).inverseMass), 8.0, 1e-9);
}

// Кто будит спящую стопку из трёх кубов и что с ней станет: за 30 кадров верх обязан уйти на moved, м; сразу после
// первого кадра не спит никто.
void changesWake() {
    const struct {
        const char* what;
        std::function<void(World&)> change;
        double moved;
    } cases[] = {
        {"толчок", [](World& world) { world.body(BodyId(3)).linearMomentum = {8, 0, 0}; }, 1e-2},
        {"опора убрана", [](World& world) { world.body(BodyId(1)).position.x += 3; }, 0.15},
        {"пол опустился", [](World& world) { world.body(BodyId(0)).position.y -= 0.1; }, 0.09},
        {"пол поехал", [](World& world) { world.body(BodyId(0)).drivenVelocity = {0.3, 0, 0}; }, 2e-2},
        {"тяжесть вбок", [](World& world) { world.gravity = {6, -9.81, 0}; }, 1e-2},
        {"нижний куб меньше",
         [](World& world) { world.body(BodyId(1)).shape = Body::box({0.1, 0.05, 0.1}, 1000).shape; }, 4e-2},
        {"сон выключен, пружина",
         [](World& world) { addTether(world, BodyId(0), {1, 0.5, 0}, BodyId(3), {0, 0.5, 0}, 400, 10); }, 1e-2},
    };
    for (const auto& each : cases) {
        World world = stack(3);
        run(world, kLull);
        CHECK(world.report().asleep == 3, "%s: до перемены спит %d из 3", each.what, world.report().asleep);
        const Vector3 top = world.body(BodyId(3)).position;
        each.change(world);
        world.step(kFrame);
        CHECK(world.report().asleep == 0, "%s: после первого кадра спит %d", each.what, world.report().asleep);
        double moved = 0;
        for (int frame = 0; frame < 30; ++frame)
            world.step(kFrame), moved = std::max(moved, double((world.body(BodyId(3)).position - top).length()));
        CHECK(moved > each.moved, "%s: верх стопки сдвинулся на %.3g мм, ждали больше %.3g", each.what, 1e3 * moved,
              1e3 * each.moved);
    }
    World world = stack(3);
    run(world, kLull), world.sleeping = false, run(world, 2);
    CHECK(world.report().asleep == 0, "сон выключен, а спит %d", world.report().asleep);
}

// Слабая сила разгоняет спавшее тело, как и любое: v = a t. Порог сна она переходит лишь за секунду.
void weakForceMoves() {
    World world = sleepy({});
    const BodyId ball = world.addBody(Body::sphere(0.1, 1000));
    run(world, kLull);
    CHECK(world.report().asleep == 1, "шар в пустоте не уснул");
    const Real mass = 1 / world.mass(ball).inverseMass, push = Real(0.03);
    for (int frame = 0; frame < 60; ++frame) world.body(ball).force = {push * mass, 0, 0}, world.step(kFrame);
    CHECK_NEAR(double(world.body(ball).linearVelocity().x), 0.03, 1e-6);
}

// Удар по спящим — тот же, что по бодрым: импульс всех тел в каждом кадре прежний, а шар не входит в куб глубже 5 мм,
// допуска проверки пути.
void strikeKeepsMomentum(bool sleeping) {
    World world = sleepy({});
    world.sleeping = sleeping;
    const BodyId near = world.addBody(Body::box({0.1, 0.1, 0.1}, 1000)),
                 far = world.addBody(Body::box({0.1, 0.1, 0.1}, 1000, {0.2, 0, 0}));
    run(world, kLull);
    CHECK(world.report().asleep == (sleeping ? 2 : 0), "кубов в пустоте спит %d", world.report().asleep);
    Body ball = Body::sphere(0.1, 1000, {-3, 0, 0}); // по центрам: кубы не крутятся
    ball.linearMomentum = {20 / ball.mass.inverseMass, 0, 0};
    const Vector3 before = ball.linearMomentum;
    const BodyId flying = world.addBody(ball);
    double lost = 0, inside = 0;
    for (int frame = 0; frame < 30; ++frame) {
        world.step(kFrame);
        Vector3 sum;
        for (const Body& body : world.bodies()) sum += body.linearMomentum;
        lost = std::max(lost, double((sum - before).length() / before.length()));
        inside = std::max(
            inside, double(world.body(flying).position.x + Real(0.1) - (world.body(near).position.x - Real(0.1))));
    }
    CHECK(lost < 1e-5, "удар по спящим потерял долю импульса %.3g", lost);
    CHECK(inside < 5.01e-3, "шар вошёл в спавший куб на %.3g мм", 1e3 * inside);
    CHECK(world.body(far).linearVelocity().x > 1, "дальний куб не получил удара: %.3g м/с",
          double(world.body(far).linearVelocity().x));
}

// Импульсы касаний и сочленений переживают сон: разбуженные стоят, а не оседают заново. points — решать точно или
// проходами.
void loadsOutliveSleep(int points) {
    World world = stack(8);
    world.settings.conePoints = points;
    run(world, 300);
    CHECK(world.report().asleep == 8, "стопка из восьми кубов не уснула: спит %d", world.report().asleep);
    world.wake(BodyId(1));
    double jolt = 0;
    for (int frame = 0; frame < 5; ++frame) world.step(kFrame), jolt = std::max(jolt, fastest(world));
    CHECK(world.report().asleep == 0, "разбуженная стопка спит: %d", world.report().asleep);
    CHECK(jolt < 2e-3, "точек %d: разбуженная стопка дрогнула, %.3g мм/с", points, 1e3 * jolt);

    World hung = sleepy();
    const BodyId hook = hung.addBody(anchor());
    BodyId above = hook;
    for (int k = 1; k <= 4; ++k) {
        const BodyId link = hung.addBody(Body::box({0.02, 0.1, 0.02}, 1000, {0, Real(-0.2) * k, 0}));
        addBallJoint(hung, above, link, {0, Real(-0.2) * k + Real(0.1), 0}), above = link;
    }
    run(hung, 300);
    CHECK(hung.report().asleep == 4, "висящая цепочка не уснула: спит %d", hung.report().asleep);
    hung.wake(above), hung.step(kFrame);
    CHECK(hung.report().asleep == 0, "от одного звена проснулись не все: спит %d", hung.report().asleep);
    for (int frame = 0; frame < 5; ++frame) hung.step(kFrame), jolt = std::max(jolt, fastest(hung));
    CHECK(jolt < 2e-3, "разбуженная цепочка дрогнула, %.3g мм/с", 1e3 * jolt);
}

// Кубы в 1 мм друг от друга — одна куча: уснули все и не будят друг друга; новое тело вдали их не трогает.
void sleepIsSteady() {
    World world = sleepy();
    world.addBody(slab());
    for (int i = 0; i < 6; ++i) world.addBody(Body::box({0.1, 0.1, 0.1}, 1000, {Real(0.201) * i, 0.1, 0}));
    run(world, 2 * kLull);
    CHECK(world.report().asleep == 6, "ряд кубов не уснул: спит %d из 6", world.report().asleep);
    int woken = 0;
    for (int frame = 0; frame < 120; ++frame) {
        if (frame == 60) world.addBody(Body::sphere(0.1, 1000, {0, 3, 3}));
        world.step(kFrame), woken += world.report().asleep < 6;
    }
    CHECK(woken == 0, "спящий ряд просыпался %d кадров", woken);
}

// Стержень у предела хода шарнира спит вместе с шарниром; привод его будит.
void driveWakes(World world, int framesToSleep) {
    const BodyId base = world.addBody(anchor());
    const BodyId bar = world.addBody(Body::box({0.3, 0.03, 0.03}, 1000, {0.3, 0, 0}));
    HingeJoint& elbow = addHinge(world, base, bar, {}, {0, 0, 1});
    elbow.lower = Real(-0.6);
    run(world, framesToSleep);
    CHECK(world.report().asleep == 1, "стержень у предела не уснул");
    elbow.holdSpeed = true, elbow.driveSpeed = 1;
    run(world, 30);
    CHECK(world.report().asleep == 0 && double(coordinate(world, elbow)) > -0.2,
          "привод не поднял стержень: угол %.3f рад", double(coordinate(world, elbow)));
}

// Кадр стал другой длины, пока стопка спала: импульсы её касаний — за прежний подшаг, но проснувшись она стоит.
void frameLengthChanges() {
    for (const Real frame : {kFrame / 4, 4 * kFrame}) {
        World world = stack(5);
        run(world, 80);
        CHECK(world.report().asleep == 5, "стопка не уснула");
        world.step(frame), world.wake(BodyId(3));
        double jolt = 0;
        for (int k = 0; k < 5; ++k) world.step(frame), jolt = std::max(jolt, fastest(world));
        CHECK(world.report().asleep == 0 && jolt < 1e-3, "кадр %.3g с: разбуженная стопка дрогнула, %.3g мм/с",
              double(frame), 1e3 * jolt);
    }
}

// Движимая стенка налетает на спящий куб издалека и ведёт его перед собой: проснись он кадром позже, она вошла бы в
// него на полкорпуса.
void wallWakes() {
    World world = stack(1);
    run(world, kLull);
    CHECK(world.report().asleep == 1, "куб на полу не уснул");
    Body wall = Body::box({0.05, 0.3, 0.5}, 0, {-1.55, 0.35, 0});
    wall.drivenVelocity = {10, 0, 0};
    const BodyId pusher = world.addBody(wall);
    double inside = 0;
    for (int frame = 0; frame < 20; ++frame)
        world.step(kFrame),
            inside = std::max(inside, double(world.body(pusher).position.x - world.body(BodyId(1)).position.x) + 0.15);
    CHECK(inside < 1e-3 && world.body(BodyId(1)).position.x > 1,
          "стенка вошла в спавший куб на %.3g мм, он в x = %.3f м", 1e3 * inside,
          double(world.body(BodyId(1)).position.x));
}

// Тело, которое ещё выталкивает из глубины, скорости не имеет, но движется: уснуть ему рано.
void sunkenStaysAwake() {
    World world = stack(1);
    world.sleepTime = Real(0.02), world.body(BodyId(1)).position.y -= Real(0.05);
    run(world, 60);
    CHECK_NEAR(double(world.body(BodyId(1)).position.y), 0.1, 5e-4);
}

// Куб на медленной платформе едет с ней, а не засыпает: 3 см/с — тише порога сна.
void carriedStaysAwake() {
    World world = sleepy();
    Body plate = slab();
    plate.drivenVelocity = {0.03, 0, 0};
    world.addBody(plate);
    const BodyId cube = world.addBody(Body::box({0.1, 0.1, 0.1}, 1000, {0, 0.1, 0}));
    run(world, 180);
    CHECK_NEAR(double(world.body(cube).position.x), 0.09, 1e-3);
}

// Стопка из пяти кубов по 40 см в точном шаге.
World exactStack() {
    World world = sleepyExact();
    world.addBody(slab());
    for (int k = 0; k < 5; ++k) world.addBody(Body::box({0.2, 0.2, 0.2}, 1000, {0, 0.2 + 0.4 * k, 0}));
    return world;
}

// Стопка засыпает через полсекунды покоя и стоит там же, где стояла.
void exactStackSleepsAndWakes() {
    World world = exactStack();
    run(world, 20);
    CHECK(world.report().asleep == 0, "стопка уснула раньше времени: спит %d тел", world.report().asleep);
    const Vector3 top = world.bodies()[5].position;
    run(world, 40);
    CHECK(world.report().asleep == 5, "в покоящейся стопке спит %d тел из 5", world.report().asleep);
    CHECK(double((world.bodies()[5].position - top).length()) < 1e-9, "уснувшая стопка сдвинулась на %.2e м",
          double((world.bodies()[5].position - top).length()));
    CHECK_NEAR(1 / double(world.mass(BodyId(5)).inverseMass), 64.0, 1e-9);
    // Импульс будит весь остров: верхний куб улетает, нижние снова считаются.
    world.body(BodyId(5)).linearMomentum = {64 * 2, 0, 0};
    world.step(kFrame);
    CHECK(world.report().asleep == 0, "после толчка спит %d тел", world.report().asleep);
    CHECK(double(world.bodies()[5].position.x) > 0.02, "разбуженный куб не сдвинулся: x = %.4f м",
          double(world.bodies()[5].position.x));
}

// Шар на 20 м/с летит в спящую стопку: она просыпается до удара, шар её не пролетает.
void ballWakesExactStack() {
    World world = exactStack();
    run(world, 60);
    CHECK(world.report().asleep == 5, "перед ударом спит %d тел из 5", world.report().asleep);
    Body ball = Body::sphere(0.15, 3000, {-4, 1.0, 0});
    ball.linearMomentum = {20 / ball.mass.inverseMass, 0, 0};
    const BodyId id = world.addBody(ball);
    double fastest = 0;
    for (int step = 0; step < 30; ++step) {
        world.step(kFrame);
        for (int k = 1; k <= 5; ++k)
            fastest = std::fmax(fastest, double(world.bodies()[size_t(k)].linearVelocity().length()));
    }
    CHECK(fastest > 0.5, "спящая стопка не получила удара: наибольшая скорость куба %.3f м/с", fastest);
    CHECK(double(world.body(id).linearVelocity().length()) < 19, "шар прошёл сквозь спящую стопку: скорость %.2f м/с",
          double(world.body(id).linearVelocity().length()));
}

} // namespace

void restingIslandsTests() {
    stackSleeps(), changesWake(), weakForceMoves();
    for (bool sleeping : {false, true}) strikeKeepsMomentum(sleeping);
    for (int points : {0, 4096}) loadsOutliveSleep(points);
    sleepIsSteady(), driveWakes(sleepy(), 240), frameLengthChanges(), wallWakes(), sunkenStaysAwake(),
        carriedStaysAwake();
    exactStackSleepsAndWakes(), ballWakesExactStack(), driveWakes(sleepyExact(), 150);
}
