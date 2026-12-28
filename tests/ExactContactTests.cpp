// Точный шаг там, где точка касания уходит за отрезок: качение через кромку, скольжение вертящегося диска, линия
// касания.
#include "Check.hpp"

#include "collision/PairFinder.hpp"
#include "collision/shapes/Support.hpp"
#include "dynamics/exact/EdgeLine.hpp"
#include "dynamics/exact/PairFriction.hpp"
#include "math/AndersonMixing.hpp"
#include "world/World.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace {
using namespace kp;

// Цилиндр наклонён на 45° кромкой вверх, шар впятеро меньше стоит на ней и скатывается. Удары неупругие, трение только
// отнимает энергию.
void ballOverRimGainsNoEnergy() {
    const Real radius = Real(0.05), size = Real(0.25), top = size * std::sqrt(Real(2)),
               quarter = Real(3.14159265358979) / 4;
    Real worst = 0;
    for (int start = 0; start < 10; ++start) {
        World world;
        Body cylinder = Body::cylinder(size, size, 0, {});
        cylinder.orientation = Quaternion{std::cos(quarter / 2), 0, 0, std::sin(quarter / 2)}.unit();
        world.addBody(cylinder);
        const BodyId id = world.addBody(Body::sphere(radius, 1000, {Real(0.001) * start, top + radius, 0}));
        const Real weight = Real(9.81) / world.body(id).mass.inverseMass;
        const auto energy = [&] { return kineticEnergyOf(world.body(id)) + weight * world.body(id).position.y; };
        Real lowest = energy();
        for (int frame = 0; frame < 60; ++frame) {
            world.step(Real(1) / 60);
            worst = std::max(worst, (energy() - lowest) / (weight * radius)), lowest = std::min(lowest, energy());
        }
    }
    CHECK(worst < 2e-2, "качение через кромку добавило %.2e от m g R", worst);
}

// Диск скользит по полу и вертится вокруг вертикали: трение направлено против скольжения каждой точки, и снос тормозит
// только его доля. Точки опоры диска лежат на его кромке R, момент инерции m R²/2, и точка под углом α едет со
// скоростью (v + R ω sin α, R ω cos α):
//   v' = −μ g ⟨(v + R ω sin α) / s⟩,  (R ω)' = −2 μ g ⟨(R ω + v sin α) / s⟩,  s — её длина, ⟨⟩ — среднее по кромке.
void spinningDiskSlidesFarther() {
    const Real radius = Real(0.3), friction = Real(0.5), gravity = Real(9.81), speed = 1, spin = 20,
               seconds = Real(0.5);
    World world;
    Body floor = Body::box({5, 0.5, 5}, 0, {0, -0.5, 0});
    floor.friction = friction;
    world.addBody(floor);
    Body disk = Body::cylinder(0.01, radius, 1000, {0, Real(0.01) + Real(5e-5), 0});
    disk.linearMomentum = {speed / disk.mass.inverseMass, 0, 0},
    disk.angularMomentum = {0, spin / disk.mass.inverseInertia.y, 0};
    disk.friction = friction;
    const BodyId id = world.addBody(disk);
    for (int frame = 0; frame < int(seconds * 60); ++frame) world.step(Real(1) / 60);
    Real v = speed, rim = radius * spin, path = 0;
    const int parts = 5000, points = 360;
    for (int k = 0; k < parts; ++k) {
        const Real t = seconds / parts;
        Real slide = 0, twist = 0; // средние по кромке
        for (int i = 0; i < points; ++i) {
            const Real sine = std::sin(2 * Real(3.14159265358979323846) * (i + Real(0.5)) / points);
            const Real length = std::sqrt(v * v + rim * rim + 2 * v * rim * sine);
            slide += (v + rim * sine) / (length * points), twist += (rim + v * sine) / (length * points);
        }
        path += v * t, v -= friction * gravity * slide * t, rim -= 2 * friction * gravity * twist * t;
    }
    const Body& after = world.body(id);
    CHECK(std::fabs(after.position.x - path) < 0.01 * path, "путь вертящегося диска %.4f м вместо %.4f",
          after.position.x, path);
    CHECK(std::fabs(after.angularVelocity().y * radius - rim) < 0.02 * rim, "скорость кромки %.4f м/с вместо %.4f",
          after.angularVelocity().y * radius, rim);
}

// Неподвижный куб, повёрнутый на 45°: ребро наверху, вдоль z.
Body beamEdgeUp(Real half) {
    Body beam = Body::box({half, half, half}, 0, {});
    beam.orientation =
        Quaternion{std::cos(Real(3.14159265358979) / 8), 0, 0, std::sin(Real(3.14159265358979) / 8)}.unit();
    return beam;
}

// Цилиндр лежит образующей вдоль ребра бруса: касание — отрезок, и держат его два конца, а не случайная точка между
// ними.
void edgeAlongCylinderTouchesInTwoPoints() {
    const Real half = Real(0.5), top = half * std::sqrt(Real(2)), radius = Real(0.1), length = Real(0.2);
    World world;
    world.addBody(beamEdgeUp(half));
    Body cylinder = Body::cylinder(length, radius, 1000, {0, top + radius + Real(5e-5), 0});
    cylinder.orientation = Quaternion{1, 1, 0, 0}.unit();
    world.addBody(cylinder);
    std::vector<ContactPair> pairs = PairFinder(world.bodies(), world.gravity).pairs(0);
    spanEdgeLines(pairs, world.bodies());
    CHECK(pairs.size() == 1 && pairs[0].manifold.count == 2, "точек касания ребра и цилиндра: %d",
          pairs.empty() ? 0 : pairs[0].manifold.count);
    if (pairs.empty()) return;
    for (const ContactPoint& point : pairs[0].manifold.points) {
        CHECK_NEAR(std::fabs(point.onB.z), length - kSharpestEdge, 1e-9); // острая кромка цилиндра скруглена на 32 мкм
        CHECK_NEAR(point.separation, 5e-5, 1e-9);
    }
}

// Капсула концом стоит на ребре бруса, ось вдоль ребра под углом: касание — точка шара. Линия из двух совпавших точек
// считала плечо как у лежащей образующей и накачивала энергию.
void edgeUnderCapsuleEndTouchesInOnePoint() {
    const Real half = Real(0.5), top = half * std::sqrt(Real(2)), radius = Real(0.1), length = Real(0.2),
               lean = Real(0.3);
    World world;
    world.addBody(beamEdgeUp(half));
    const Real tilt = Real(3.14159265358979) / 2 - lean; // ось капсулы в плоскости ребра, поднята над ним на lean
    Body capsule = Body::capsule(length, radius, 1000, {});
    capsule.orientation = Quaternion{std::cos(tilt / 2), std::sin(tilt / 2), 0, 0}.unit();
    capsule.position = Vector3{0, top + radius + Real(5e-5), 0} + capsule.orientation.rotate({0, length, 0});
    world.addBody(capsule);
    std::vector<ContactPair> pairs = PairFinder(world.bodies(), world.gravity).pairs(0);
    spanEdgeLines(pairs, world.bodies());
    CHECK(pairs.size() == 1 && pairs[0].manifold.count == 1, "точек касания ребра и конца капсулы: %d",
          pairs.empty() ? 0 : pairs[0].manifold.count);
}

// Цилиндр лежит почти вдоль края грани, повёрнут на 0,01 рад и наклонён на 0,001: вершина бруса уже вошла в него на 28
// мкм, а оба конца образующей внутри грани стоят выше. Глубочайшая точка обязана быть в площадке.
void cylinderAlongFaceBorderKeepsDeepestPoint() {
    const Real half = Real(0.05), radius = Real(0.05), quarter = Real(3.14159265358979) / 2;
    Body beam = Body::box({half, half, half}, 0, {0, -half, 0}),
         roll = Body::cylinder(2 * half, radius, 1000, {half, radius + Real(2e-5), 0});
    roll.orientation = Quaternion::fromRotationVector({0, Real(0.01), 0}) *
                       Quaternion::fromRotationVector({Real(0.001) + quarter, 0, 0});
    const std::vector<Body> bodies{beam, roll};
    std::vector<ContactPair> pairs = PairFinder(bodies, {}).pairs(0);
    addDeepestPoints(pairs, bodies);
    Real least = 1;
    for (const ContactPair& pair : pairs)
        for (const ContactPoint& point : pair.manifold.points) least = std::min(least, point.separation);
    CHECK_NEAR(least, separationOf(beam, roll).distance, 1e-6);
}

// Шар скользит без трения по неподвижному шару: пока опора давит, центр обязан идти по сфере радиуса R + r + зазор.
// Прогноз: уход за шаг 1/60 с — до порога измеренного зазора 10⁻¹⁰ м; по одной кривизне начала отрезка он третьего
// порядка, ~10⁻⁵ м.
void slidingBallKeepsItsGap() {
    const Real big = 1, small = Real(0.1), gap = Real(5e-5), start = Real(0.1);
    World world;
    Body ground = Body::sphere(big, 0, {});
    ground.friction = 0;
    world.addBody(ground);
    Body ball = Body::sphere(small, 1000, (big + small + gap) * Vector3{std::sin(start), std::cos(start), 0});
    ball.friction = 0;
    const BodyId id = world.addBody(ball);
    Real worst = 0, before = big + small + gap;
    int frames = 0;
    for (; frames < 60 && world.body(id).position.y > Real(0.75) * (big + small);
         ++frames) { // отрыв — при cos θ = 2/3 cos θ₀
        world.step(Real(1) / 60);
        const Real now = world.body(id).position.length();
        worst = std::max(worst, std::fabs(now - before)), before = now;
    }
    CHECK(frames > 10, "шар ушёл за %d кадров", frames);
    CHECK(worst < 2e-10, "зазор скользящего шара ушёл за шаг на %.1e м", worst);
}

// Домик из 20 карт в четыре этажа, карты под 25° от отвеса, на этаж одно перекрытие. Наименьшее трение, при котором
// есть уравновешенные силы внутри конусов, — 0,3470586975 (линейное программирование по силам в точках касания). Домик
// сдвинут на shift, м. Уход карт за десять кадров, м.
Real houseMoves(Real share, Real shift) {
    const Real friction = share * Real(0.3470586975), height = Real(0.2), foot = Real(0.011), top = Real(0.003),
               sheet = Real(0.01), slope = Real(0.4663076581549986);
    const Real run = height * slope + top, pitch = 2 * run + Real(0.03);
    World world;
    const auto add = [&](Body body) { body.friction = friction, world.addBody(body); };
    add(Body::box({5, 0.5, 5}, 0, {0, -0.5, 0}));
    for (int level = 0; level < 4; ++level) {
        const Real base = level * (height + sheet), half = pitch * (3 - level) / 2;
        for (int card = 0; card < 2 * (4 - level); ++card) {
            const Real side = card % 2 ? 1 : -1, middle = pitch * (card / 2) - half;
            std::vector<Vector3> points;
            for (const Vector3& p :
                 {Vector3{-run, 0, 0}, Vector3{foot - run, 0, 0}, Vector3{0, height - (foot - top) / slope, 0},
                  Vector3{0, height, 0}, Vector3{-top, height, 0}})
                for (Real z : {Real(-0.075), Real(0.075)})
                    points.push_back({shift + middle - side * p.x, base + p.y, z});
            add(Body::hull(points, 700));
        }
        if (level < 3)
            add(Body::box({half + Real(0.01), sheet / 2, 0.075}, 700, {shift, base + height + sheet / 2, 0}));
    }
    const std::vector<Body> start = world.bodies();
    for (int frame = 0; frame < 10; ++frame) world.step(Real(1) / 60);
    Real most = 0;
    for (size_t i = 0; i < start.size(); ++i)
        most = std::max(most, (world.bodies()[i].position - start[i].position).length());
    return most;
}

// У самого предела трения подходящие силы есть, и решатель обязан их найти. Он обрывал подбор раньше: из одинаковых
// домиков, сдвинутых на миллиметры, то есть отличных округлением в 16-м знаке, падал каждый восьмой. Сдвиги — те, на
// которых он падал.
void cardHouseStandsToTheFrictionLimit() {
    for (int place : {0, 6, 21, 22, 25, 30, 49, 53, 55}) {
        const Real moved = houseMoves(Real(1.03), Real(0.007) * place);
        CHECK(moved < 1e-9, "домик на месте %d ушёл на %.1e м", place, moved);
    }
}

// Куб едет на вращающемся столе или скользит по неподвижному полу. Тела записаны в мир в двух порядках: наибольшее
// расхождение мест куба за секунду, м. У двух лежащих друг на друге граней порядок решает, чья из них опорная, и
// только.
Real orderMatters(Vector3 tableSpin, Vector3 speed) {
    Body table = Body::box({3, 0.25, 3}, 0, {0, -0.25, 0}), cube = Body::box({0.05, 0.05, 0.05}, 1000, {0.5, 0.05, 0});
    table.friction = cube.friction = Real(0.5), table.drivenSpin = tableSpin;
    cube.linearMomentum = (1 / cube.mass.inverseMass) * speed,
    cube.angularMomentum = {0, tableSpin.y / cube.mass.inverseInertia.y, 0};
    World one, two;
    one.addBody(table), two.addBody(cube);
    const BodyId first = one.addBody(cube), second = BodyId(0);
    two.addBody(table);
    Real most = 0;
    for (int frame = 0; frame < 60; ++frame) {
        one.step(Real(1) / 60), two.step(Real(1) / 60);
        most = std::max(most, (one.body(first).position - two.body(second).position).length());
    }
    return most;
}

void orderOfBodiesChangesNothing() {
    const Real riding = orderMatters({0, 2, 0}, {0, 0, -1}), sliding = orderMatters({}, {2, 0, 1});
    CHECK(riding < 1e-9, "порядок тел увёл куб на вращающемся столе на %.1e м", riding);
    CHECK(sliding < 1e-9, "порядок тел увёл скользящий куб на %.1e м", sliding);
}

// Повторение z ← M z + c с собственными числами M 3, −2 и 0,5 само расходится; ускорение Андерсона находит неподвижную
// точку линейного отображения за столько кругов, сколько у неё направлений, и ещё один.
void mixingFindsFixedPointOfDivergingIteration() {
    AndersonMixing mixing(StepArray<Real>{1, 1, 1});
    StepArray<Real> z{0, 0, 0};
    const auto image = [](const StepArray<Real>& at) {
        return StepArray<Real>{3 * at[0] + at[1] + 1, -2 * at[1] + at[2] - 1, Real(0.5) * at[2] + 2};
    };
    for (int round = 0; round < 5; ++round) z = mixing.next(z, image(z));
    const StepArray<Real> after = image(z);
    for (size_t i = 0; i < 3; ++i) CHECK_NEAR(after[i], z[i], 1e-10);
}

// Стенка толкает ящик по полу: восемь точек опоры на шесть степеней свободы. Цели лишних точек расходятся на допуск
// прошлого отрезка, и с центром добавки kProximal, который едет за силами, силы ползли круг за кругом, 49 кругов на
// отрезок. Подбор, оборванный по терпению (25), тратит не меньше 26.
void pushedBoxNeedsFewRounds() {
    World world;
    world.addBody(Body::box({5, Real(0.5), 5}, 0, {0, Real(-0.5), 0}));
    Body pusher = Body::box({Real(0.05), Real(0.2), Real(0.3)}, 0, {0, Real(0.25), 0});
    pusher.drivenVelocity = {Real(0.5), 0, 0};
    world.addBody(pusher);
    world.addBody(Body::box({Real(0.2), Real(0.2), Real(0.2)}, 1000, {Real(0.5), Real(0.2), 0}));
    int rounds = 0;
    for (int frame = 0; frame < 240; ++frame)
        world.step(Real(1) / 60), rounds = std::max(rounds, world.report().solverIterations);
    CHECK(rounds <= 25, "кругов подбора на отрезок: %d", rounds);
}

// Трение на границе предела — наименьшее ½ xᵀ K x − pullᵀ x при (1 + |(x₀, x₁)|²/a²)(1 + x₂²/b²) <= 2: остаток
// скольжения pull − K x лежит вдоль наружной нормали предела, внутри предела он нулевой.
void frictionLimitIsOptimal() {
    std::uint64_t state = 7;
    const auto roll = [&] { // SplitMix64, [0, 1)
        std::uint64_t z = (state += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull, z = (z ^ (z >> 27)) * 0x94D049BB133111EBull, z ^= z >> 31;
        return Real(z >> 11) / Real(9007199254740992.0);
    };
    Real outside = 0, unbalanced = 0;
    int onLimit = 0;
    for (int trial = 0; trial < 20000; ++trial) {
        Real root[3][3];
        PairFriction::Response k{};
        for (auto& row : root)
            for (Real& value : row) value = 2 * roll() - 1;
        for (size_t i = 0; i < 3; ++i)
            for (size_t j = 0; j < 3; ++j)
                k[i][j] = root[i][0] * root[j][0] + root[i][1] * root[j][1] + root[i][2] * root[j][2] +
                          (i == j ? Real(0.01) : Real(0));
        const Real slide = std::pow(Real(10), 4 * roll() - 2), twist = std::pow(Real(10), 4 * roll() - 2);
        const PairFriction::Slip pull = {2 * roll() - 1, 2 * roll() - 1, 2 * roll() - 1},
                                 x = PairFriction::withinLimit(k, pull, slide, twist);
        const Real slideShare = (x[0] * x[0] + x[1] * x[1]) / (slide * slide),
                   twistShare = x[2] * x[2] / (twist * twist);
        const Real share = slideShare + twistShare + slideShare * twistShare;
        outside = std::max(outside, share - 1);
        // В долях предела y нормаль — (y₀ (1 + τ²), y₁ (1 + τ²), y₂ (1 + t²)), и остаток g = λ · нормаль с λ >= 0.
        const Real scale[3] = {slide, slide, twist};
        const Real normal[3] = {x[0] / slide * (1 + twistShare), x[1] / slide * (1 + twistShare),
                                x[2] / twist * (1 + slideShare)};
        const Real length = normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2];
        Real along = 0, size = 0, pulled = 0, rest = 0, g[3];
        for (size_t i = 0; i < 3; ++i)
            g[i] = scale[i] * (pull[i] - k[i][0] * x[0] - k[i][1] * x[1] - k[i][2] * x[2]), along += g[i] * normal[i],
            pulled = std::max(pulled, std::fabs(scale[i] * pull[i]));
        size = share > Real(0.999999) ? std::max(along, Real(0)) / length : Real(0), onLimit += size > 0;
        for (size_t i = 0; i < 3; ++i) rest = std::max(rest, std::fabs(g[i] - size * normal[i]));
        unbalanced = std::max(unbalanced, rest / pulled);
    }
    CHECK(outside < 1e-12, "трение вышло за предел на %.1e", outside);
    CHECK(unbalanced < 1e-9, "остаток скольжения не по нормали предела: %.1e", unbalanced);
    CHECK(onLimit > 1000 && onLimit < 19000, "на пределе %d проб из 20 000", onLimit);
}

// Два подвижных тела с обратными массами 1 и 2 кг⁻¹, ещё два неподвижны.
// По оси x строки J равны (−1,+1), (+1,−1), (0,−1), (0,0). Оракул — J diag(1,2) Jᵀ.
void contactResponseWithFixedBodies() {
    std::vector<Body> bodies(4);
    bodies[0].mass.inverseMass = 1;
    bodies[1].mass.inverseMass = 2;
    const StepArray<ContactSystem::Line> lines{
        {0, 1, {1, 0, 0}, {}, {}}, {1, 0, {1, 0, 0}, {}, {}}, {1, 2, {1, 0, 0}, {}, {}}, {2, 3, {1, 0, 0}, {}, {}}};
    const auto matrix = ContactSystem::responseMatrix(bodies, lines);
    CHECK(matrix.size() == lines.size(), "получено %zu строк вместо %zu", matrix.size(), lines.size());
    if (matrix.size() != lines.size()) return;
    CHECK(matrix[3].empty(), "связь неподвижных тел получила %zu столбцов отклика", matrix[3].size());
    const Real expected[3][3] = {{3, -3, -2}, {-3, 3, 2}, {-2, 2, 2}};
    for (size_t i = 0; i < 3; ++i) {
        const auto& row = matrix[i];
        CHECK(row.size() == 3, "в строке %zu получено %zu столбцов вместо трёх", i, row.size());
        if (row.size() != 3) continue;
        for (size_t j = 0; j < 3; ++j)
            CHECK(row[j].column == j && row[j].value == expected[i][j],
                  "A[%zu,%zu]: столбец %zu, отклик %g, ожидалось %g", i, j, row[j].column, double(row[j].value),
                  double(expected[i][j]));
    }
}

} // namespace

void exactContactTests() {
    ballOverRimGainsNoEnergy();
    spinningDiskSlidesFarther();
    edgeAlongCylinderTouchesInTwoPoints();
    edgeUnderCapsuleEndTouchesInOnePoint();
    cylinderAlongFaceBorderKeepsDeepestPoint();
    slidingBallKeepsItsGap();
    cardHouseStandsToTheFrictionLimit();
    orderOfBodiesChangesNothing();
    mixingFindsFixedPointOfDivergingIteration();
    pushedBoxNeedsFewRounds();
    frictionLimitIsOptimal();
    contactResponseWithFixedBodies();
}
