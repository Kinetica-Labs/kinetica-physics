// Тела из частей: масса и касание составного тела, земля из треугольников и по карте высот.
#include "Check.hpp"
#include "TestWorld.hpp"

#include "body/CompoundBodyBuilder.hpp"
#include "collision/PairFinder.hpp"
#include "collision/shapes/Meshes.hpp"

#include <array>
#include <cmath>
#include <vector>

namespace {
using namespace kp;
using namespace kp::test;

// Брусок, сложенный из двух половин, — тот же брусок: масса, центр масс, моменты инерции.
void halvesMakeTheWhole() {
    const Body whole = Body::box({0.2, 0.1, 0.3}, 700, {1, 2, 3});
    const Body halves = CompoundBodyBuilder::compound(
        {Body::box({0.1, 0.1, 0.3}, 700, {0.9, 2, 3}), Body::box({0.1, 0.1, 0.3}, 700, {1.1, 2, 3})});
    CHECK_NEAR(double(halves.mass.inverseMass), double(whole.mass.inverseMass), 1e-12 * double(whole.mass.inverseMass));
    CHECK(double((halves.position - whole.position).length()) < 1e-12, "центр масс составного бруска смещён на %.2e м",
          double((halves.position - whole.position).length()));
    // Главные оси составного тела могут быть переставлены; сравниваются моменты вокруг осей мира.
    for (Vector3 axis : {Vector3{1, 0, 0}, Vector3{0, 1, 0}, Vector3{0, 0, 1}}) {
        const double expected = double(axis.dot(whole.inverseInertiaTimes(axis))),
                     got = double(axis.dot(halves.inverseInertiaTimes(axis)));
        CHECK_NEAR(got, expected, 1e-10 * expected);
    }
    CHECK(halves.partCount() == 2, "у составного бруска частей %d", halves.partCount());
}

// Тот же составной брусок падает на пол и лежит так же, как цельный.
void halvesRestLikeTheWhole() {
    double rest[2] = {};
    for (int compound = 0; compound < 2; ++compound) {
        World world;
        world.addBody(slab(2));
        const BodyId id = world.addBody(
            compound ? CompoundBodyBuilder::compound({Body::box({0.1, 0.1, 0.3}, 700, {-0.1, 0.4, 0}),
                                                      Body::box({0.1, 0.1, 0.3}, 700, {0.1, 0.4, 0})})
                     : Body::box({0.2, 0.1, 0.3}, 700, {0, 0.4, 0}));
        run(world, 90);
        rest[compound] = double(world.body(id).position.y);
        CHECK(double(world.body(id).linearVelocity().length()) < 1e-6,
              "брусок (составной: %d) на полу движется: %.2e м/с", compound,
              double(world.body(id).linearVelocity().length()));
    }
    CHECK_NEAR(rest[1], rest[0], 2e-5);
    CHECK_NEAR(rest[0], 0.1, 1.5e-4);
}

// Невыпуклое тело: уголок из двух брусков стоит на полу, а шар катится по его полке во
// внутренний угол и останавливается там, касаясь обеих полок.
void ballRollsIntoCorner() {
    World world;
    world.addBody(slab(2));
    const BodyId angle = world.addBody(CompoundBodyBuilder::compound(
        {Body::box({0.4, 0.05, 0.3}, 2000, {0, 0.05, 0}), Body::box({0.05, 0.3, 0.3}, 2000, {-0.35, 0.4, 0})}));
    const BodyId ball = world.addBody(Body::sphere(0.1, 500, {-0.05, 0.2, 0}));
    // Качение без проскальзывания влево: v = −0,3 м/с, ω = v / r вокруг z.
    world.body(ball).linearMomentum = {Real(-0.3) / world.body(ball).mass.inverseMass, 0, 0};
    world.body(ball).angularMomentum = {0, 0, 3 / world.body(ball).mass.inverseInertia.z};
    bool stalled = false;
    double deepest = 0;
    for (int step = 0; step < 240; ++step) {
        world.step(kFrame);
        stalled = stalled || world.report().stalled;
        for (int part = 0; part < 2; ++part)
            deepest = std::fmax(deepest, double(overlapDepth(world.body(angle).part(part), world.body(ball))));
    }
    CHECK(!stalled, "шаг с уголком остановился раньше времени");
    CHECK(deepest < 2 * double(kOverlap), "шар вошёл в уголок на %.2e м", deepest);
    CHECK(double(world.body(ball).linearVelocity().length()) < 1e-4 &&
              double(world.body(ball).angularVelocity().length()) < 1e-3,
          "шар в углу движется: %.2e м/с, %.2e рад/с", double(world.body(ball).linearVelocity().length()),
          double(world.body(ball).angularVelocity().length()));
    CHECK(double(world.body(angle).linearVelocity().length()) < 1e-4, "уголок движется: %.2e м/с",
          double(world.body(angle).linearVelocity().length()));
    CHECK(std::fabs(double(world.body(ball).position.x) + 0.2) < 3e-4 &&
              std::fabs(double(world.body(ball).position.y) - 0.2) < 3e-4,
          "шар остановился в (%.5f, %.5f) м вместо (−0,2, 0,2)", double(world.body(ball).position.x),
          double(world.body(ball).position.y));
}

// Пол 4 × 4 м из 32 треугольников: клетки по метру, каждая разрезана диагональю.
TriangleMesh squareFloor() {
    TriangleMesh floor;
    for (int k = 0; k <= 4; ++k)
        for (int i = 0; i <= 4; ++i) floor.vertices.push_back({Real(i - 2), 0, Real(k - 2)});
    for (int k = 0; k < 4; ++k)
        for (int i = 0; i < 4; ++i) {
            const int v = 5 * k + i;
            floor.triangles.push_back({v, v + 5, v + 6}), floor.triangles.push_back({v, v + 6, v + 1});
        }
    return floor;
}

// Брусок лежит на стыке четырёх клеток: стоит на высоте своей половины и не движется.
void boxRestsOnTriangles() {
    World world;
    world.addBody(CompoundBodyBuilder::ground(squareFloor()));
    CHECK(world.bodies()[0].partCount() == 32 && world.bodies()[0].hasInfiniteMass(), "пол из треугольников: частей %d",
          world.bodies()[0].partCount());
    const BodyId box = world.addBody(Body::box({0.3, 0.1, 0.3}, 1000, {0, 0.3, 0}));
    run(world, 120);
    CHECK_NEAR(double(world.body(box).position.y), 0.1, 1.5e-4);
    CHECK(double(world.body(box).linearVelocity().length()) < 1e-6,
          "брусок на полу из треугольников движется: %.2e м/с", double(world.body(box).linearVelocity().length()));
}

// Карта высот 5 × 5 узлов с шагом 1 м, высота всюду 0,3 м: 32 треугольника наружу вверх, брусок
// с полувысотой 0,1 стоит на 0,4 м.
void boxRestsOnHeightfield() {
    const TriangleMesh field = heightfieldMesh(std::vector<Real>(25, Real(0.3)), 5, 5, 1);
    CHECK(field.vertices.size() == 25 && field.triangles.size() == 32, "карта высот: вершин %zu, треугольников %zu",
          field.vertices.size(), field.triangles.size());
    for (const std::array<int, 3>& t : field.triangles) {
        const Vector3 a = field.vertices[size_t(t[0])],
                      normal = (field.vertices[size_t(t[1])] - a).cross(field.vertices[size_t(t[2])] - a);
        CHECK_NEAR(double(normal.y), 1, 1e-12);
    }
    CHECK_NEAR(double(field.vertices[0].x), -2, 0);
    CHECK_NEAR(double(field.vertices[24].z), 2, 0);
    World world;
    world.addBody(CompoundBodyBuilder::ground(field));
    const BodyId box = world.addBody(Body::box({0.3, 0.1, 0.3}, 1000, {0.2, 0.6, -0.3}));
    run(world, 120);
    CHECK_NEAR(double(world.body(box).position.y), 0.4, 1.5e-4);
}

// Брусок скользит через швы между треугольниками: путь до остановки — v² / (2 μ g), как на
// цельном полу, и швы его не подбрасывают.
void boxSlidesAcrossSeams() {
    World world;
    world.addBody(CompoundBodyBuilder::ground(squareFloor()));
    Body box = Body::box({0.1, 0.05, 0.1}, 1000, {-1.3, 0.05, 0.37});
    box.linearMomentum = {3 / box.mass.inverseMass, 0, 0};
    const BodyId id = world.addBody(box);
    double highest = 0;
    for (int step = 0; step < 120; ++step) {
        world.step(kFrame);
        highest = std::fmax(highest, double(world.body(id).position.y));
    }
    CHECK_NEAR(double(world.body(id).position.x) + 1.3, 9 / (2 * 0.5 * 9.81), 2e-3);
    CHECK(highest < 0.05 + 1.5e-4, "шов подбросил брусок на %.2e м", highest - 0.05);
    // Дерево частей отбирает те же пары и в том же порядке, что перебор всех частей.
    std::vector<Body> plain = world.bodies();
    CHECK(plain[0].partTree != nullptr, "у пола из 32 треугольников нет дерева частей");
    plain[0].partTree = nullptr;
    const std::vector<ContactPair> fast = PairFinder(world.bodies(), world.gravity).pairs(Real(1) / 60),
                                   slow = PairFinder(plain, world.gravity).pairs(Real(1) / 60);
    bool same = fast.size() == slow.size() && !fast.empty();
    for (size_t i = 0; same && i < fast.size(); ++i)
        same = fast[i].a == slow[i].a && fast[i].b == slow[i].b && fast[i].partA == slow[i].partA &&
               fast[i].partB == slow[i].partB && fast[i].distance == slow[i].distance;
    CHECK(same, "дерево частей дало %zu пар, перебор — %zu, или пары разные", fast.size(), slow.size());
    CHECK(std::fabs(double(world.body(id).position.z) - 0.37) < 1e-3, "брусок на швах увело вбок на %.2e м",
          std::fabs(double(world.body(id).position.z) - 0.37));
}

} // namespace

void compoundBodyTests() {
    halvesMakeTheWhole();
    halvesRestLikeTheWhole();
    ballRollsIntoCorner();
    boxRestsOnTriangles();
    boxRestsOnHeightfield();
    boxSlidesAcrossSeams();
}
