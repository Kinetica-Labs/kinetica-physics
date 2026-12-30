// Кто с кем сталкивается и что видит луч.
#include "Check.hpp"
#include "TestWorld.hpp"

#include "body/CompoundBodyBuilder.hpp"
#include "collision/narrowphase/ClosestPoints.hpp"
#include "collision/shapes/Capsule.hpp"
#include "collision/shapes/ConvexHull.hpp"
#include "collision/shapes/Sphere.hpp"

#include <cmath>
#include <memory>
#include <random>

namespace {
using namespace kp;
using namespace kp::test;

// Фильтр столкновений в обоих шагах: куб одной группы с полом проходит сквозь пол свободным падением — за 1 с с высоты
// 0,5 м до 0,5 − g/2 = −4,405 м; допуск — ошибка схемы первого порядка g h t = 0,164 м при h = 1/60 с. Тот же куб без
// фильтра лежит на полу: допуск 1 см.
void filterLetsBodiesThrough() {
    for (const StepMethod method : kStepMethods)
        for (const bool filtered : {false, true}) {
            World world = worldOf(method);
            Body floor = slab(), box = Body::box({0.5, 0.5, 0.5}, 1000, {0, 0.5, 0});
            floor.filter.group = box.filter.group = filtered ? 1 : 0;
            world.addBody(floor);
            const BodyId cube = world.addBody(box);
            run(world, 60);
            const double y = double(world.body(cube).position.y), expected = filtered ? 0.5 - 9.81 / 2 : 0.5;
            CHECK(std::abs(y - expected) < (filtered ? 0.164 : 0.01), "%s шаг, %s: высота куба %.4f м, ждали %.4f",
                  nameOf(method), filtered ? "с фильтром" : "без фильтра", y, expected);
        }
}

// Кто с кем не сталкивается (Body::filter) — проверка из ветки редактора (7b2dc05). Два бруска, поставленные один в
// другой, без фильтра расталкиваются; из одной группы, или когда один пропускает метку другого, — стоят, как стояли,
// а с полом сталкиваются оба. Луч с исключённым телом не видит и тех, кого оно не касается.
void collisionFilter() {
    const auto overlapped = [](int groupA, int groupB, std::uint64_t marksB, std::uint64_t ignoresA) {
        World world = weightless();
        Body a = Body::box({0.5, 0.5, 0.5}, 1000, {0, 0.5, 0}), b = Body::box({0.5, 0.5, 0.5}, 1000, {0.6, 0.5, 0});
        a.filter.group = groupA, b.filter.group = groupB, b.filter.marks = marksB, a.filter.ignores = ignoresA;
        const BodyId first = world.addBody(a), second = world.addBody(b);
        run(world, 30);
        return double((world.body(second).position - world.body(first).position).length());
    };
    CHECK(overlapped(0, 0, 0, 0) > 0.9, "бруски без фильтра не растолкались: между центрами %.3f м",
          overlapped(0, 0, 0, 0));
    CHECK_NEAR(overlapped(1, 1, 0, 0), 0.6, 1e-9);
    CHECK_NEAR(overlapped(0, 0, 0b10, 0b10), 0.6, 1e-9);
    CHECK(overlapped(1, 2, 0b10, 0b01) > 0.9, "бруски разных групп с непересекающимися метками не растолкались");
    World world;
    world.addBody(slab());
    Body link = Body::box({0.2, 0.2, 0.2}, 1000, {0, 1, 0});
    link.filter.group = 3;
    const BodyId falling = world.addBody(link);
    run(world, 120);
    CHECK_NEAR(world.body(falling).position.y, 0.2, 2e-3); // своя группа не мешает падать на пол
    Body car = Body::box({0.2, 0.2, 0.2}, 1000, {3, 1, 0}), wall = Body::box({0.1, 1, 1}, 0, {4, 1, 0}),
         other = Body::box({0.2, 0.2, 0.2}, 0, {3.5, 1, 0});
    car.filter.ignores = 0b1, other.filter.marks = 0b1;
    const BodyId sensor = world.addBody(car), behind = world.addBody(wall);
    world.addBody(other);
    const CastHit seen = castRay(world.bodies(), {{3, 1, 0}, {1, 0, 0}}, &world.body(sensor));
    CHECK(seen.body == int(behind), "луч датчика упёрся в тело %d, которого его тело не касается, а не в стену",
          seen.body);
}

// Луч через сцену: то, чем тело выбирают мышью.
void rayFindsNearestBody() {
    World world = weightless();
    const BodyId ball = world.addBody(Body::sphere(0.5, 1000, {0, 1, 0}));
    const BodyId box = world.addBody(Body::box({0.5, 0.5, 0.5}, 1000, {2, 0.5, 0}));
    const BodyId ring = world.addBody(CompoundBodyBuilder::torus(0.5, 0.1, 1000, {0, 0, 4}));
    const CastHit onBall = castRay(world, {{0, 1, 5}, {0, 0, -3}, 100});
    CHECK(onBall.body == int(ball), "луч вдоль −z попал в тело %d, а не в шар", onBall.body);
    CHECK_NEAR(onBall.distance, 4.5, 1e-6); // тор лежит ниже луча
    const CastHit onBox = castRay(world, {{2, 5, 0}, {0, -1, 0}});
    CHECK(onBox.body == int(box), "луч сверху попал в тело %d, а не в куб", onBox.body);
    CHECK_NEAR(onBox.distance, 4, 1e-6);
    CHECK_NEAR(onBox.normal.y, 1, 1e-6);
    CHECK_NEAR(onBox.point.y, 1, 1e-6);
    const CastHit first = castRay(world, {{-5, 1, 0}, {1, 0, 0}});
    CHECK(first.body == int(ball), "из двух тел на пути луч выбрал не ближнее");
    CHECK_NEAR(first.distance, 4.5, 1e-6);
    CHECK_NEAR(first.normal.x, -1, 1e-6);
    CHECK(!castRay(world, {{-5, 1, 0}, {-1, 0, 0}}), "луч, идущий от тел, во что-то попал");
    CHECK(!castRay(world, {{-5, 1, 0}, {1, 0, 0}, 4}), "луч короче расстояния до тела в него попал");
    // Тор — составное тело: сквозь отверстие луч проходит, в трубку попадает.
    CHECK(!castRay(world, {{0, 5, 4}, {0, -1, 0}}), "луч прошёл не сквозь отверстие тора");
    const CastHit onRing = castRay(world, {{0.5, 5, 4}, {0, -1, 0}});
    CHECK(onRing.body == int(ring), "луч над трубкой тора в него не попал");
    CHECK_NEAR(onRing.distance, 4.9, 0.02);
}

// Проезд формы по формулам: шар над кубом, куб ребром вниз, капсула в проёме шире и уже себя, старт внутри тела.
void shapeCastStopsAtFirstTouch() {
    World world = weightless();
    const BodyId box = world.addBody(Body::box({0.5, 0.5, 0.5}, 1000, {0, 0.5, 0}));
    const CastHit ball = castShape(world, Sphere(Real(0.3)), {}, {{0.2, 5, 0}, {0, -2, 0}});
    CHECK(ball.body == int(box), "шар не доехал до куба");
    CHECK_NEAR(ball.distance, 3.7, 1e-6);
    CHECK_NEAR((ball.point - Vector3{0.2, 1, 0}).length(), 0, 1e-6);
    CHECK_NEAR((ball.normal - Vector3{0, 1, 0}).length(), 0, 1e-6);

    const Quaternion edgeDown = Quaternion::fromRotationVector({0, 0, kPi / 4});
    const CastHit edge = castShape(world, ConvexHull::box({0.5, 0.5, 0.5}), edgeDown, {{0, 5, 0}, {0, -1, 0}});
    CHECK_NEAR(edge.distance, 4 - std::sqrt(0.5), 1e-6);
    CHECK(!castShape(world, Sphere(Real(0.3)), {}, {{0, 5, 0}, {0, -1, 0}, Real(3.6)}), "путь короче, а касание есть");
    CHECK(!castShape(world, Sphere(Real(0.3)), {}, {{0.9, 5, 0}, {0, -1, 0}}), "шар прошёл мимо, а касание есть");
    const CastHit inside = castShape(world, Sphere(Real(0.3)), {}, {{0, 0.5, 0}, {1, 0, 0}});
    CHECK(inside && inside.distance == 0, "старт внутри тела: путь %g вместо нуля", double(inside.distance));

    for (const Real gap : {Real(0.59), Real(0.61)}) {
        World door = weightless();
        for (const Real side : {-1, 1}) door.addBody(Body::box({1, 1, 0.1}, 0, {side * (1 + gap / 2), 0, 0}));
        const bool isStopped = bool(castShape(door, Capsule(Real(0.5), Real(0.3)), {}, {{0, 0, -3}, {0, 0, 1}, 6}));
        CHECK(isStopped == (gap < 0.6), "капсула шириной 0,6 м и проём %g м", double(gap));
    }
}

// Случайные бруски, шары и капсулы: за микрометр до остановки зазор есть, но не больше микрометра с допуском касания;
// не остановилась — зазор есть на всём пути. В самой точке остановки ядра касаются, и расстояние там не определено.
void shapeCastAgreesWithDistance() {
    std::mt19937 random(7);
    const auto pick = [&](double from, double to) { return Real(from + (to - from) * (random() / 4294967296.0)); };
    const auto vector = [&](double size) { return Vector3{pick(-size, size), pick(-size, size), pick(-size, size)}; };
    const auto shape = [&](unsigned kind) -> std::unique_ptr<ConvexShape> {
        if (kind % 3 == 0) return std::make_unique<Sphere>(pick(0.1, 0.5));
        if (kind % 3 == 1) return std::make_unique<Capsule>(pick(0.1, 0.5), pick(0.1, 0.4));
        return std::make_unique<ConvexHull>(ConvexHull::box({pick(0.1, 0.5), pick(0.1, 0.5), pick(0.1, 0.5)}));
    };
    constexpr Real kBefore = Real(1e-6); // м
    int hits = 0, early = 0, late = 0;
    for (int trial = 0; trial < 3000; ++trial) {
        Body target = Body::box({pick(0.1, 0.6), pick(0.1, 0.6), pick(0.1, 0.6)}, 0, vector(0.5));
        target.orientation = Quaternion::fromRotationVector(vector(3));
        const auto mover = shape(random());
        const Quaternion turn = Quaternion::fromRotationVector(vector(3));
        const Vector3 from = Vector3{-3, 0, 0} + vector(1), to = Vector3{3, 0, 0} + vector(1);
        const Real length = (to - from).length();
        const Vector3 unit = (1 / length) * (to - from);
        const auto gapAt = [&](Real path) {
            const ClosestPoints closest = closestPoints(*mover, {from + path * unit, turn}, *target.shape,
                                                        target.shapePose());
            return closest.coresOverlap ? Real(-1) : closest.distance;
        };
        const CastHit hit = castShape({target}, *mover, turn, {from, unit, length});
        const Real free = hit ? hit.distance : length;
        hits += bool(hit);
        early += hit && gapAt(free - kBefore) > kBefore + 2e-7;
        bool isFree = gapAt(free - kBefore) > 0;
        for (int k = 0; k < 50; ++k) isFree = isFree && gapAt(free * k / 50) > 0;
        late += !isFree;
    }
    CHECK(hits > 500 && hits < 2900, "проезд формы: касаний %d из 3000", hits);
    CHECK(early == 0 && late == 0, "проезд формы: рано остановилась %d раз, поздно — %d", early, late);
}

// Кто в области: шар радиуса 1 вокруг начала. Тор — составное тело: шарик в его отверстии тора не касается.
void overlapFindsWhoIsInside() {
    World world = weightless();
    const BodyId touching = world.addBody(Body::sphere(0.5, 1000, {1.49, 0, 0}));
    world.addBody(Body::sphere(0.5, 1000, {0, 1.51, 0}));
    const BodyId gone = world.addBody(Body::sphere(0.5, 1000));
    const BodyId corner = world.addBody(Body::box({0.5, 0.5, 0.5}, 0, {-1.05, -1.05, -1.05})); // угол в 0,95 м
    world.addBody(Body::box({0.5, 0.5, 0.5}, 0, {1.09, -1.09, -1.09}));                         // угол в 1,02 м
    world.removeBody(gone);
    const std::vector<BodyId> found = overlapShape(world, Sphere(1), {{0, 0, 0}, {}});
    CHECK(found == (std::vector<BodyId>{touching, corner}), "в области найдено %d тел вместо двух", int(found.size()));

    World ring = weightless();
    ring.addBody(CompoundBodyBuilder::torus(0.5, 0.1, 1000));
    CHECK(overlapShape(ring, Sphere(Real(0.3)), {{0, 0, 0}, {}}).empty(), "шарик в отверстии коснулся тора");
    CHECK(overlapShape(ring, Sphere(Real(0.45)), {{0, 0, 0}, {}}).size() == 1, "шарик шире отверстия тора не коснулся");
}

} // namespace

void filterAndRayTests() {
    filterLetsBodiesThrough();
    collisionFilter();
    rayFindsNearestBody();
    shapeCastStopsAtFirstTouch();
    shapeCastAgreesWithDistance();
    overlapFindsWhoIsInside();
}
