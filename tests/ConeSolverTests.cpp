// Точный решатель островов: разложение матрицы по телам, круг проксимального метода — против их определений; закон
// Кулона, опрокидывание и законы сохранения — на сценах с точным ответом.
#include "Check.hpp"
#include "dynamics/cone_solver/FrictionSpread.hpp"
#include "dynamics/cone_solver/ConeMath.hpp"

#include "body/CompoundBodyBuilder.hpp"
#include "dynamics/cone_solver/SingleBodySolver.hpp"
#include "dynamics/cone_solver/ProximalRound.hpp"
#include "dynamics/cone_solver/ConeSolver.hpp"
#include "dynamics/realtime/RealtimeStep.hpp"
#include "world/StepObserver.hpp"
#include "world/World.hpp"
#include "world/WorldJoints.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <random>
#include <set>

namespace {
using namespace kp;

constexpr Real kFrame = Real(1) / 60;

struct Dice { // постоянное зерно
    std::mt19937_64 engine{2026};
    Real between(Real low, Real high) { return low + (high - low) * Real(engine() >> 11) / Real(9007199254740992.0); }
    int upTo(int most) { return int(engine() % std::uint64_t(most + 1)); }
    Vector3 inCube(Real half) { return {between(-half, half), between(-half, half), between(-half, half)}; }
};

Real& at(BodyMatrix::Twist& v, int k) { return reinterpret_cast<Real*>(k < 3 ? &v.linear : &v.angular)[k % 3]; }

// Матрица из блоков 6 × 6 решает то же, что плотная: A = Σ k GᵀG по связям и единице на диагонали, связи — цепь, кольцо
// и случайные. Мало строк G и k = 10⁶ — звенья, упёртые одной точкой: блоки тел почти вырождены. Остаток — в долях |A|
// |x|: до четырёх ошибок округления на строку, 4 · 90 · 1,1e-16.
void matrixSolvesBlocks(int most, double stiffness) {
    Dice dice;
    double worst = 0;
    for (int trial = 0; trial < 200; ++trial) {
        const int bodies = 1 + dice.upTo(14), size = 6 * bodies;
        std::vector<std::pair<int, int>> pairs;
        for (int i = 0; i + 1 < bodies; ++i)
            if (trial % 3 != 1) pairs.emplace_back(i, i + 1);
        for (int k = dice.upTo(bodies); k > 0 && bodies > 1; --k)
            if (const int a = dice.upTo(bodies - 1), b = dice.upTo(bodies - 1); a != b)
                pairs.push_back(std::minmax(a, b));
        std::sort(pairs.begin(), pairs.end()), pairs.erase(std::unique(pairs.begin(), pairs.end()), pairs.end());
        std::vector<double> dense(size_t(size * size), 0);
        const auto entry = [&](int row, int column) -> double& { return dense[size_t(row * size + column)]; };
        for (int i = 0; i < size; ++i) entry(i, i) = 1;
        for (const auto& [a, b] : pairs) {
            std::vector<std::array<double, 12>> g(size_t(1 + dice.upTo(most - 1)));
            for (auto& row : g)
                for (double& value : row) value = std::sqrt(stiffness) * double(dice.between(-1, 1));
            const auto place = [&, first = a, second = b](int k) { return k < 6 ? 6 * first + k : 6 * second + k - 6; };
            for (int i = 0; i < 12; ++i)
                for (int j = 0; j < 12; ++j)
                    for (const auto& row : g) entry(place(i), place(j)) += row[i] * row[j];
        }
        BodyMatrix matrix;
        BodyMatrix::Pairs links(pairs.begin(), pairs.end());
        matrix.build(bodies, links), matrix.clear();
        const auto fill = [&](BodyMatrix::Block& block, int row, int column) {
            for (int i = 0; i < 6; ++i)
                for (int j = 0; j < 6; ++j) at(block.rows[i], j) = entry(6 * row + i, 6 * column + j);
        };
        for (int b = 0; b < bodies; ++b) matrix.diagonal(b) = {}, fill(matrix.diagonal(b), b, b);
        for (size_t k = 0; k < pairs.size(); ++k) {
            const auto [a, b] = pairs[k];
            matrix.link(k) = {}, matrix.firstIsRow(k) ? fill(matrix.link(k), a, b) : fill(matrix.link(k), b, a);
        }
        StepArray<BodyMatrix::Twist> x(size_t(bodies) + 1);
        for (int b = 0; b < bodies; ++b)
            for (int k = 0; k < 6; ++k) at(x[size_t(b)], k) = dice.between(-1, 1);
        StepArray<BodyMatrix::Twist> right = x;
        matrix.factor(), matrix.solve(x);
        double largest = 0, longest = 0;
        for (const double value : dense) largest = std::max(largest, std::fabs(value));
        for (int i = 0; i < size; ++i) longest = std::max(longest, std::fabs(double(at(x[size_t(i / 6)], i % 6))));
        for (int i = 0; i < size; ++i) {
            double left = -double(at(right[size_t(i / 6)], i % 6));
            for (int j = 0; j < size; ++j) left += entry(i, j) * double(at(x[size_t(j / 6)], j % 6));
            worst = std::max(worst, std::fabs(left) / (largest * longest));
        }
    }
    CHECK(worst < 4e-14, "остаток системы по блокам при жёсткости %.0e — %.3g от |A| |x|", stiffness, worst);
}

// Тела исключаются по наименьшему числу соседей, при равенстве — по номеру: умножений в разложении столько же, сколько
// у прямого перебора.
void eliminationTakesLeastConnected() {
    Dice dice;
    for (int trial = 0; trial < 60; ++trial) {
        const int bodies = 1 + dice.upTo(trial % 4 ? 40 : 200);
        std::set<std::pair<int, int>> pairs;
        for (int i = 0; trial % 2 && i + 1 < bodies; ++i) pairs.emplace(i, i + 1);
        for (int k = dice.upTo(2 * bodies); k > 0 && bodies > 1; --k)
            if (const int a = dice.upTo(bodies - 1), b = dice.upTo(bodies - 1); a != b) pairs.insert(std::minmax(a, b));
        std::vector<std::set<int>> near(static_cast<size_t>(bodies));
        for (const auto& [a, b] : pairs) near[size_t(a)].insert(b), near[size_t(b)].insert(a);
        std::set<int> left;
        for (int i = 0; i < bodies; ++i) left.insert(i);
        size_t products = 0;
        while (!left.empty()) {
            const int next = *std::min_element(left.begin(), left.end(), [&](int a, int b) {
                return near[size_t(a)].size() < near[size_t(b)].size();
            });
            const std::set<int> around = near[size_t(next)];
            products += around.size() * (around.size() - 1) / 2 + 2 * around.size(), left.erase(next);
            for (const int a : around)
                near[size_t(a)].insert(around.begin(), around.end()), near[size_t(a)].erase(a),
                    near[size_t(a)].erase(next);
        }
        BodyMatrix matrix;
        matrix.build(bodies, BodyMatrix::Pairs(pairs.begin(), pairs.end()));
        CHECK(matrix.products() == products, "тел %d, связей %zu: умножений %zu вместо %zu", bodies, pairs.size(),
              matrix.products(), products);
    }
}

// Случайные тела и площадки между ними и опорой.
void scatter(StepArray<ConeBody>& to, StepArray<ConePatch>& patches, Dice& dice) {
    const int bodies = 1 + dice.upTo(5);
    for (int b = 0; b < bodies; ++b) {
        ConeBody& body = to.emplace_back();
        body.mass = dice.between(1, 30);
        const Vector3 inertia = body.mass * Vector3{dice.between(0.005, 0.02), dice.between(0.005, 0.02),
                                                    dice.between(0.005, 0.02)};
        body.inertia[0] = Lanes{inertia.x, 0, 0, 0}, body.inertia[1] = Lanes{0, inertia.y, 0, 0},
        body.inertia[2] = Lanes{0, 0, inertia.z, 0};
        body.inverseInertia[0] = Lanes{1 / inertia.x, 0, 0, 0}, body.inverseInertia[1] = Lanes{0, 1 / inertia.y, 0, 0},
        body.inverseInertia[2] = Lanes{0, 0, 1 / inertia.z, 0};
    }
    for (int i = dice.upTo(9); i >= 0; --i) {
        ConePatch& patch = patches.emplace_back();
        patch.a = dice.upTo(bodies) - 1, patch.b = dice.upTo(bodies - 1);
        if (patch.a == patch.b) patch.a = -1;
        patch.pointCount = 1 + dice.upTo(3), patch.friction = all(dice.between(0, 1));
        const Vector3 way = dice.inCube(1), n = (1 / way.length()) * way,
                      side = n.cross(kp::abs(n.x) < Real(0.6) ? Vector3{1, 0, 0} : Vector3{0, 1, 0}),
                      t = (1 / side.length()) * side;
        patch.axes[0] = wide(packed(n)), patch.axes[1] = wide(packed(t)), patch.axes[2] = wide(packed(n.cross(t)));
        for (int k = 0; k < patch.pointCount; ++k) {
            const Vector3 armA = dice.inCube(0.15), armB = dice.inCube(0.15);
            patch.armA.x[k] = armA.x, patch.armA.y[k] = armA.y, patch.armA.z[k] = armA.z, patch.armB.x[k] = armB.x,
            patch.armB.y[k] = armB.y, patch.armB.z[k] = armB.z;
        }
    }
}

// Остров для одного круга: импульсы λ₀ — внутри конусов, цели b и скорости — около единицы.
void fillIsland(ConeSystem& system, Dice& dice) {
    system.clear(), scatter(system.bodies, system.patches, dice);
    system.build(Real(1) / 120);
    for (size_t b = 0; b < system.bodies.size(); ++b)
        system.velocity[b] = {packed(dice.inCube(1)), packed(dice.inCube(5))};
    for (size_t i = 0; i < system.patches.size(); ++i)
        for (int k = 0; k < system.patches[i].pointCount; ++k) {
            ConePoints& c = system.points[i];
            c.startImpulse.x[k] = dice.between(0, 1),
            c.startImpulse.y[k] = Real(0.7) * system.patches[i].friction[k] * c.startImpulse.x[k] * dice.between(-1, 1);
            c.startImpulse.z[k] = Real(0.7) * system.patches[i].friction[k] * c.startImpulse.x[k] * dice.between(-1, 1);
            c.bias.x[k] = dice.between(-1, 1), c.bias.y[k] = dice.between(-1, 1), c.bias.z[k] = dice.between(-1, 1);
            if (dice.upTo(1))
                c.coneFriction[k] =
                    system.patches[i].friction[k]; // стоящая точка; иначе скользящая: её трение не больше заданного
            else c.cylinderLimit[k] = system.patches[i].friction[k] * c.startImpulse.x[k] * dice.between(1, 2);
        }
}

// Ответ круга: M (v − v₀) = Jᵀ (λ − λ₀) — импульс не теряется, и λ = P_K(λ₀ − ρ (J v + b)) — с точностью, с которой
// круг просили решить.
void roundSolvesItsProblem() {
    Dice dice;
    ConeSystem system;
    ProximalRound round(system);
    double lost = 0, off = 0;
    int leaped = 0;
    constexpr int kTrials = 400;
    for (int trial = 0; trial < kTrials; ++trial) {
        fillIsland(system, dice);
        system.setSoftness(trial % 2 ? kImpactSoftness : Real(1e-4));
        const StepArray<BodyMatrix::Twist> before = system.velocity;
        round.setTolerance(Real(1e-3), 1, true), round.saveStartVelocities(), round.restart(), round.newtonSteps = 0;
        const bool quick = round.solvePrimalDual(40, false);
        if (!quick) round.solveByLineSearch(400);
        leaped += quick, round.commitSolution(1);
        StepArray<BodyMatrix::Twist> force(system.velocity.size());
        for (size_t i = 0; i < system.patches.size(); ++i) {
            const ConePatch& p = system.patches[i];
            const ConePoints& c = system.points[i];
            accumulateImpulses(p, p.impulse - c.startImpulse, force.data());
            const Lanes3 wrong = projectOntoCoulomb(c,
                                                    c.startImpulse -
                                                        c.stiffness *
                                                            (relativePointVelocity(p, system.velocity.data()) + c.bias),
                                                    p.friction) -
                                 p.impulse;
            for (int k = 0; k < p.pointCount; ++k)
                off = std::max(off, std::sqrt(double(wrong.x[k] * wrong.x[k] + wrong.y[k] * wrong.y[k] +
                                                     wrong.z[k] * wrong.z[k])) /
                                        double(c.stiffness[k]));
        }
        for (size_t b = 0; b < system.bodies.size(); ++b) {
            const BodyMatrix::Twist left = momentum(system.bodies[b], system.velocity[b] - before[b]) - force[b];
            lost = std::max(lost, std::sqrt(double(dot(left, left))) / double(system.bodies[b].mass));
        }
    }
    CHECK(lost < 1e-9, "импульс островов теряется: %.3g м/с", lost);
    CHECK(off < 10 * double(round.tolerance()), "закон круга нарушен на %.3g м/с при точности %.3g", off,
          double(round.tolerance()));
    CHECK(leaped > kTrials / 2, "прямо-двойственный метод сошёлся в %d из %d", leaped, kTrials);
}

// Тело килограммов в десять на одной — трёх гранях неровной опоры: до четырёх точек на каждой, нормали — вверх с
// разбросом.
void restOnFacets(ConeSystem& system, Dice& dice) {
    system.clear();
    ConeBody& body = system.bodies.emplace_back();
    body.mass = dice.between(1, 30);
    const Vector3 inertia = body.mass *
                            Vector3{dice.between(0.005, 0.02), dice.between(0.005, 0.02), dice.between(0.005, 0.02)};
    for (int k = 0; k < 3; ++k) body.inertia[k][k] = inertia[k], body.inverseInertia[k][k] = 1 / inertia[k];
    for (int i = dice.upTo(2); i >= 0; --i) {
        ConePatch& patch = system.patches.emplace_back();
        (dice.upTo(1) ? patch.a : patch.b) = 0, patch.pointCount = 1 + dice.upTo(3),
                                  patch.friction = all(dice.between(0, 1));
        const Real up = patch.a ? 1 : -1; // нормаль — от a к b
        const Vector3 way = Vector3{0, up, 0} + dice.inCube(0.3), n = (1 / way.length()) * way,
                      side = n.cross(Vector3{1, 0, 0}), t = (1 / side.length()) * side;
        patch.axes[0] = wide(packed(n)), patch.axes[1] = wide(packed(t)), patch.axes[2] = wide(packed(n.cross(t)));
        for (int k = 0; k < patch.pointCount; ++k) {
            const Vector3 arm = dice.inCube(0.1) - Vector3{0, 0.1, 0};
            Lanes3& to = patch.a ? patch.armB : patch.armA;
            to.x[k] = arm.x, to.y[k] = arm.y, to.z[k] = arm.z;
        }
    }
    system.build(Real(1) / 120);
}

// Одно тело: ответ — закон Кулона каждой точки по его определению, M (v − v₀) = Jᵀ (λ − λ₀). Скользившая до толчка
// точка: λ_n ≥ 0 ⟂ u_n ≥ 0, трение μ λ_n против скольжения; стоявшая: λ — ближайшая точка конуса к λ − m u. Задачи
// нарочно далеки от ответа: в сценах сходится 98–99 из ста, остальное решают круги.
void loneBodyObeysCoulomb() {
    Dice dice;
    ConeSystem system;
    SingleBodySolver lone(system);
    double off = 0, lost = 0;
    int solved = 0, sliding = 0;
    constexpr int kTrials = 20000;
    constexpr Real kExact = Real(1e-7);
    for (int trial = 0; trial < kTrials; ++trial) {
        restOnFacets(system, dice);
        const BodyMatrix::Twist before{packed(dice.inCube(1) - Vector3{0, 1, 0}), packed(dice.inCube(5))};
        system.velocity[0] = before;
        for (size_t i = 0; i < system.patches.size(); ++i) {
            ConePoints& c = system.points[i];
            const ConePatch& p = system.patches[i];
            for (int k = 0; k < p.pointCount; ++k) {
                c.startImpulse.x[k] = std::max(Real(0), dice.between(-1, 1)),
                c.startImpulse.y[k] = Real(0.7) * p.friction[k] * c.startImpulse.x[k] * dice.between(-1, 1);
                c.bias.x[k] = std::max(Real(0), dice.between(-1, 1)), c.wasSliding[k] = Real(dice.upTo(1));
            }
            c.currentImpulse = c.startImpulse,
            c.axisVelocity = relativePointVelocity(p, system.velocity.data()) + c.bias;
        }
        if (!lone.solve(before, kExact)) continue;
        ++solved, sliding += !lone.commitSolution(before, 1);
        BodyMatrix::Twist force[2]{};
        for (size_t i = 0; i < system.patches.size(); ++i) {
            const ConePatch& p = system.patches[i];
            const ConePoints& c = system.points[i];
            accumulateImpulses(p, p.impulse - c.startImpulse, force);
            const Lanes3 u = relativePointVelocity(p, system.velocity.data()) + c.bias;
            for (int k = 0; k < p.pointCount; ++k) {
                const double m = double(c.effectiveMass[k]), mu = double(p.friction[k]),
                             n = double(p.impulse.x[k]) - m * double(u.x[k]);
                const double y = double(p.impulse.y[k]) - m * double(u.y[k]),
                             z = double(p.impulse.z[k]) - m * double(u.z[k]), rub = std::hypot(y, z);
                const double normal = std::max(
                                 0.0, c.wasSliding[k] <= 0 && rub > mu * n ? (n + mu * rub) / (1 + mu * mu) : n),
                             part = rub > mu * normal ? mu * normal / rub : 1;
                off = std::max(off, std::hypot(normal - double(p.impulse.x[k]), part * y - double(p.impulse.y[k]),
                                               part * z - double(p.impulse.z[k])) /
                                        m);
            }
        }
        const BodyMatrix::Twist left = momentum(system.bodies[0], system.velocity[0] - before) - force[0];
        lost = std::max(lost, std::sqrt(double(dot(left, left))) / double(system.bodies[0].mass));
    }
    CHECK(solved > kTrials * 3 / 4, "одно тело: решение найдено в %d задачах из %d", solved, kTrials);
    system.points[0].currentImpulse.x[0] = std::numeric_limits<Real>::quiet_NaN();
    CHECK(!lone.solve(system.velocity[0], kExact), "одно тело: нечисло принято за ответ");
    CHECK(sliding > solved / 10, "одно тело: скользило лишь в %d задачах", sliding);
    CHECK(off < 10 * double(kExact), "одно тело: закон Кулона нарушен на %.3g м/с", off);
    CHECK(lost < 1e-9, "одно тело: импульс теряется: %.3g м/с", lost);
}

// Удар случайного острова без внешних сил: энергия тел не выросла ни в одном, а трение каждой точки не больше μ на её
// опору. Рост — редкий: от дуги поворота, взятой в ударе, взрывались 18 островов из 100 000. Трение — в долях импульса
// до удара: удар решается с точностью kRough = 0,1, а заклиненному со всех сторон телу кругов до закона Кулона не
// хватает — таких 3–4 на тысячу.
void strikeObeysCoulomb() {
    Dice dice;
    ConeSolver solver;
    double gained = 0;
    int pressed = 0, broken = 0;
    constexpr int kTrials = 20000;
    for (int trial = 0; trial < kTrials; ++trial) {
        double excess = 0;
        solver.clear(), scatter(solver.bodies(), solver.patches(), dice);
        double before = 0, fastest = 0;
        for (ConeBody& body : solver.bodies()) {
            body.velocity = {packed(dice.inCube(5)), packed(dice.inCube(20))};
            before += double(dot(body.velocity, momentum(body, body.velocity))) / 2,
                fastest = std::max(fastest, double(kp::sqrt(sum(body.velocity.linear * body.velocity.linear))));
        }
        solver.build(Real(1) / 120), solver.solve(1, true, 30);
        double after = 0;
        for (const ConeBody& body : solver.bodies())
            after += double(dot(body.velocity, momentum(body, body.velocity))) / 2;
        gained = std::max(gained, (after - before) / before);
        for (const ConePatch& p : solver.patches())
            for (int k = 0; k < p.pointCount; ++k) {
                const double rub = std::hypot(double(p.impulse.y[k]), double(p.impulse.z[k])),
                             most = double(p.friction[k] * p.impulse.x[k]);
                excess = std::max(excess, (rub - most) / (30 * fastest)),
                pressed += p.impulse.x[k] > 0; // 30 кг — наибольшая масса тела
            }
        broken += excess > 0.1;
    }
    CHECK(pressed > 3000, "острова почти не сталкивались: давили %d точек", pressed);
    CHECK(broken < kTrials / 100, "закон Кулона нарушен в %d островах из %d", broken, kTrials);
    CHECK(gained < 1e-12, "энергия острова от удара выросла на долю %.3g", gained);
}

// Одни и те же точки в одной записи и в двух — одна задача: без трения скорости после удара единственны и сходятся с
// точностью удара (kImpactSoftness). С трением ответов у закона Кулона бывает несколько — редко.
void recordsSplitFreely() {
    Dice dice;
    ConeSolver whole, split;
    double worst = 0;
    int other = 0;
    constexpr int kTrials = 4000;
    for (int trial = 0; trial < kTrials; ++trial) {
        whole.clear(), split.clear(), scatter(whole.bodies(), whole.patches(), dice);
        double fastest = 0, apart = 0;
        for (ConeBody& body : whole.bodies()) {
            body.velocity = {packed(dice.inCube(5)), packed(dice.inCube(5))}, split.bodies().push_back(body);
            fastest = std::max(fastest, double(kp::sqrt(sum(body.velocity.linear * body.velocity.linear))));
        }
        for (ConePatch& patch : whole.patches()) {
            if (trial % 2) patch.friction = Lanes{};
            const int first = (patch.pointCount + 1) / 2;
            for (const int from : {0, first}) {
                if (from == patch.pointCount) continue;
                ConePatch& part = split.patches().emplace_back(patch);
                part.pointCount = from ? patch.pointCount - first : first, part.armA = part.armB = Lanes3{};
                for (int k = 0; k < part.pointCount; ++k)
                    for (Lanes Lanes3::*axis : {&Lanes3::x, &Lanes3::y, &Lanes3::z})
                        (part.armA.*axis)[k] = (patch.armA.*axis)[from + k],
                        (part.armB.*axis)[k] = (patch.armB.*axis)[from + k];
            }
        }
        for (ConeSolver* solver : {&whole, &split}) solver->build(Real(1) / 120), solver->solve(1, true, 30);
        for (size_t b = 0; b < whole.bodies().size(); ++b) {
            const Lanes gone = whole.bodies()[b].velocity.linear - split.bodies()[b].velocity.linear;
            apart = std::max(apart, double(kp::sqrt(sum(gone * gone))) / fastest);
        }
        if (trial % 2) worst = std::max(worst, apart);
        else other += apart > 0.02;
    }
    CHECK(worst < 1e-3, "без трения деление записи меняет скорость после удара на долю %.3g", worst);
    CHECK(other < kTrials / 2 / 20, "с трением деление записи меняет ответ в %d островах из %d", other, kTrials / 2);
}

// Куб на опоре толкают вбок всё сильнее, пока он не поедет; толчки — накатом, пока он удаётся. Скорость тела — ровно от
// тех импульсов, что записаны у точек, а трение не больше μ на опору.
void coastKeepsImpulses() {
    constexpr Real kStep = Real(1) / 480, kWeight = Real(9.81) * kStep, kHalf = Real(0.125), kMass = 8,
                   kSpin = kMass * kHalf * kHalf * 2 / 3;
    constexpr int kKicks = 400;
    ConeSolver solver;
    ConeBody& cube = solver.bodies().emplace_back();
    cube.mass = kMass, cube.gain.linear = packed({0, -kWeight, 0});
    for (int k = 0; k < 3; ++k) cube.inertia[k][k] = kSpin, cube.inverseInertia[k][k] = 1 / kSpin;
    ConePatch& sole = solver.patches().emplace_back();
    sole.a = -1, sole.b = 0, sole.pointCount = 4, sole.friction = all(Real(0.6));
    sole.axes[0] = wide(packed({0, 1, 0})), sole.axes[1] = wide(packed({1, 0, 0})),
    sole.axes[2] = wide(packed({0, 0, -1}));
    sole.armB = {Lanes{-kHalf, kHalf, kHalf, -kHalf}, all(-kHalf), Lanes{-kHalf, -kHalf, kHalf, kHalf}};
    solver.build(kStep);
    double lost = 0, over = 0;
    int coasted = 0, solved = 0;
    for (int kick = 0; kick < kKicks; ++kick) {
        const BodyMatrix::Twist free{packed({kWeight * Real(kick) / kKicks, 0, 0}), {}};
        solver.bodies()[0].velocity = free;
        const bool idle = solver.coast().runOnce(1, true);
        idle ? ++coasted : ++solved;
        if (!idle) solver.solve(1, true, 30); // и собирает накат
        else if (kick < kKicks - 1) continue;
        else solver.coast().applyToPatches();
        const ConeBody& body = solver.bodies()[0];
        const ConePatch& p = solver.patches()[0];
        BodyMatrix::Twist force[2]{};
        accumulateImpulses(p, p.impulse, force);
        const BodyMatrix::Twist left = momentum(body, body.velocity - free - body.gain) - force[0];
        lost = std::max(lost, std::sqrt(double(dot(left, left))) / double(kMass * kWeight));
        for (int k = 0; k < 4; ++k)
            over = std::max(over,
                            std::hypot(double(p.impulse.y[k]), double(p.impulse.z[k])) - 0.6 * double(p.impulse.x[k]));
    }
    CHECK(coasted > kKicks / 4 && solved > 3, "накатом прошло %d толчков, решено %d", coasted, solved);
    CHECK(lost < 1e-9, "накат теряет импульс: %.3g веса", lost);
    CHECK(over < 1e-3 * double(kMass * kWeight), "трение больше предела на %.3g веса", over / double(kMass * kWeight));
}

World stepM(Real friction, Vector3 gravity) {
    World world;
    world.method = StepMethod::Realtime, world.gravity = gravity;
    Body floor = Body::box({50, 0.5, 50}, 0, {0, -0.5, 0});
    floor.friction = friction;
    world.addBody(floor);
    return world;
}

Vector3 tilted(Real tangent) {
    return (Real(9.81) / kp::sqrt(1 + tangent * tangent)) * Vector3{tangent, -1, 0};
} // уклон — наклоном тяжести

// Закон Кулона на склоне: чуть положе предела брусок стоит на месте, круче — едет с ускорением g (sin θ − μ cos θ).
void slope() {
    for (const double tangent : {0.5 * 0.998, 0.5 * 1.01, 1.0}) {
        World world = stepM(0.5, tilted(tangent));
        Body block = Body::box({0.2, 0.1, 0.2}, 1000, {0, 0.1, 0});
        block.friction = 0.5;
        const BodyId id = world.addBody(block);
        for (int frame = 0; frame < 120; ++frame) world.step(kFrame);
        const double moved = double(world.body(id).position.x), cosine = 1 / std::sqrt(1 + tangent * tangent);
        const double expected = tangent < 0.5 ? 0 : 0.5 * 9.81 * cosine * (tangent - 0.5) * 4;
        CHECK(std::fabs(moved - expected) < 1e-6 + 2e-3 * expected,
              "уклон %.3f при трении 0,5: путь %.6f м, точный %.6f", tangent, moved, expected);
    }
}

// Опрокидывание: опора держит, пока линия веса проходит через неё. Высота центра масс 0,4, до ребра 0,1 м — предел
// уклона 0,25.
void tipping() {
    for (const double share : {0.998, 1.01}) {
        World world = stepM(4, tilted(Real(0.25 * share)));
        Body post = Body::box({0.1, 0.4, 0.1}, 1000, {0, 0.4, 0});
        post.friction = 4;
        const BodyId id = world.addBody(post);
        for (int frame = 0; frame < 240; ++frame) world.step(kFrame);
        const double lean = std::fabs(double(world.body(id).orientation.z));
        CHECK(share < 1 ? lean < 1e-6 : lean > 0.05, "уклон — %.3f предела: наклон столба %.3g", share, lean);
    }
}

// Тонна на башне из кубиков по килограмму: мягкие касания проседают или рушатся, точное решение отношения масс не
// замечает. Большой остров решают проходы (conePoints = 1), и тонну в нём держит точный блок (Pillars): первый кадр у
// него без блока.
void heavyOnLight(int conePoints, int cubes, double allowed) {
    World world = stepM(0.6, {0, -9.81, 0});
    world.settings.conePoints = conePoints;
    for (int k = 0; k < cubes; ++k)
        world.addBody(Body::box({0.05, 0.05, 0.05}, 1000, {0, Real(0.05) + Real(0.1) * k, 0}));
    const Vector3 start{0, Real(0.1) * cubes + Real(0.5), 0};
    const BodyId top = world.addBody(Body::box({0.5, 0.5, 0.5}, 1000, start));
    for (int frame = 0; frame < 600; ++frame) world.step(kFrame);
    const double moved = double((world.body(top).position - start).length());
    CHECK(moved < allowed, "точек %d, тонна на %d кубиках сдвинулась на %.3g мм", conePoints, cubes, 1e3 * moved);
}

// Шестнадцать столбиков по пять кубов, сверху падают с пяти сантиметров четыре тяжёлых: остров бурный и большой, но
// проходам его не отдают — они заталкивали бы лёгкие кубы в пол. Постройка обязана устоять, а тяжёлые — лечь на высоту
// сложенных кубов.
void heavyOnManyColumns(double heavyMass) {
    constexpr int kLayers = 5, kRow = 4;
    World world = stepM(0.5, {0, -9.81, 0});
    for (int k = 0; k < kLayers * kRow * kRow; ++k) {
        const int i = k % kRow, j = k / kRow % kRow, layer = k / (kRow * kRow);
        const Vector3 jog{Real(0.01) * (k * 7 % 5 - 2), 0, Real(0.01) * (k * 3 % 5 - 2)};
        world.addBody(Body::box({0.1, 0.1, 0.1}, 125,
                                jog + Vector3{Real(0.3) * i - Real(0.45), Real(0.12) + Real(0.25) * layer,
                                              Real(0.3) * j - Real(0.45)}));
    }
    std::vector<BodyId> heavy;
    for (int k = 0; k < 4; ++k)
        heavy.push_back(world.addBody(Body::box({0.2, 0.2, 0.2}, Real(heavyMass / 0.064),
                                                {k % 2 ? 0.25 : -0.25, Real(1.7) + Real(0.45) * (k / 2), 0})));
    for (int frame = 0; frame < 480; ++frame) world.step(kFrame);
    for (int k = 0; k < 4; ++k) {
        const double sunk = 1.2 + 0.4 * (k / 2) - double(world.body(heavy[k]).position.y);
        CHECK(std::fabs(sunk) < 2e-3, "%g кг на столбиках: тяжёлый куб %d осел на %.3g мм", heavyMass, k, 1e3 * sunk);
    }
}

// Кубы падают один за другим и складываются в столбик. Верхний отскакивает, и следующий вбивает его обратно в том же
// кадре: касания с нижним у него нет, и остановить его должна проверка пути. Глубже запаса, с которым ищутся касания
// (20 мм), кубы не входят ни при каком числе подшагов.
void cubesLandOneByOne(int count, int substeps) {
    World world = stepM(0.5, {0, -9.81, 0});
    world.settings.substeps = substeps;
    std::vector<BodyId> cubes;
    for (int k = 0; k < count; ++k)
        cubes.push_back(world.addBody(Body::box({0.125, 0.125, 0.125}, 64, {0, Real(1.125) + Real(0.375) * k, 0})));
    double deepest = 0;
    for (int frame = 0; frame < 120; ++frame) {
        world.step(kFrame);
        for (int k = 1; k < count; ++k) {
            const double apart = double(world.body(cubes[k]).position.y - world.body(cubes[k - 1]).position.y);
            deepest = std::max(deepest, 0.25 - apart);
        }
    }
    CHECK(deepest < 0.02, "%d падающих кубов, подшагов %d: вошли друг в друга на %.3g мм", count, substeps,
          1e3 * deepest);
}

// Повёрнутые кубы 0,25 м падают в кучу. Шары, вписанные в касающиеся кубы, не пересекаются, и центры стоят не ближе
// 0,25 м; удар вправе вдавить пару, но не на пятую часть куба. Ближе центры сходятся, когда поиск касаний держится
// прежних углов площадки и не видит нового, который уже внутри (reusePreviousChoice).
void turnedCubesPileUp(Dice& dice) {
    constexpr int kCubes = 200;
    World world = stepM(0.5, {0, -9.81, 0});
    std::vector<BodyId> cubes;
    for (int k = 0; k < kCubes; ++k) {
        const Vector3 place{Real(0.45) * (k % 5 - 2), Real(0.3) + Real(0.5) * (k / 25), Real(0.45) * (k / 5 % 5 - 2)};
        Body cube = Body::box({0.125, 0.125, 0.125}, 64, place);
        cube.orientation = Quaternion::fromRotationVector(dice.inCube(3));
        cubes.push_back(world.addBody(cube));
    }
    double nearest = 1;
    for (int frame = 0; frame < 120; ++frame) {
        world.step(kFrame);
        for (int i = 0; i < kCubes; ++i)
            for (int j = 0; j < i; ++j)
                nearest = std::min(nearest, double((world.body(cubes[i]).position -
                                                    world.body(cubes[j]).position).length()));
    }
    CHECK(nearest > 0.2, "куча повёрнутых кубов: центры сошлись до %.3g м", nearest);
}

// Из-под столбика вытянут куб, и столбик рушится. Нижние кубы останавливаются о пол и обломки, а остальные обязаны
// лететь: за кадр куб проходит путь своей скорости. Висящим считается падающий куб, прошедший меньше половины этого
// пути.
void fallingColumnKeepsMoving() {
    constexpr int kCubes = 400;
    constexpr Real kHalf = Real(0.1);
    constexpr Real kPull = 60000; // Н: вдвое больше трения под весом столбика
    World world = stepM(0.5, {0, -9.81, 0});
    std::vector<BodyId> cubes;
    for (int k = 0; k < kCubes; ++k)
        cubes.push_back(world.addBody(Body::box({kHalf, kHalf, kHalf}, 1000, {0, kHalf + 2 * kHalf * k, 0})));

    long falling = 0, hanging = 0;
    std::vector<Real> heights(kCubes);
    for (int frame = 0; frame < 210; ++frame) {
        Body& pulled = world.body(cubes[2]);
        if (pulled.position.x < 2 * kHalf) pulled.force = {kPull, 0, 0};
        for (int k = 0; k < kCubes; ++k) heights[k] = world.body(cubes[k]).position.y;
        world.step(kFrame);
        for (int k = 0; k < kCubes; ++k) {
            const Body& cube = world.body(cubes[k]);
            const Real fallSpeed = -cube.linearVelocity().y;
            if (heights[k] < 1.5 || fallSpeed < 5) continue;
            ++falling;
            hanging += heights[k] - cube.position.y < Real(0.5) * fallSpeed * kFrame;
        }
    }
    CHECK(falling > 10000, "столбик не рухнул: летящих кубов за все кадры %ld", falling);
    CHECK(hanging < 0.1 * falling, "падающие кубы висят в воздухе: %ld из %ld", hanging, falling);
}

// Косой удар двух вращающихся шаров в невесомости: трение раскручивает их, момент импульса пары остаётся с точностью
// float. Удар приходится на разные места кадра: сила, приложенная не в точке касания, даёт лишний момент — трение на
// недокрытый зазор. Раздвигание выключено: оно двигает позы, а не скорости, и момент меняет само.
void obliqueStrike() {
    double worst = 0, spun = 0;
    for (int trial = 0; trial < 12; ++trial) {
        World world;
        world.method = StepMethod::Realtime, world.gravity = {}, world.settings.pushSpeed = 0;
        const Real apart = Real(0.45) + Real(0.01) * trial;
        for (const Real side : {Real(-1), Real(1)}) {
            Body ball = Body::sphere(0.2, 1000, {side * apart, side * Real(0.05), 0});
            ball.friction = Real(0.6);
            ball.linearMomentum = (1 / ball.mass.inverseMass) * Vector3{-3 * side, 0, side},
            ball.angularMomentum = Vector3{0, 0, side};
            world.addBody(ball);
        }
        const auto turning = [&] {
            Vector3 total;
            for (const Body& body : world.bodies())
                total += body.position.cross(body.linearMomentum) + body.angularMomentum;
            return total;
        };
        const Vector3 first = turning(), spin = world.bodies()[0].angularMomentum;
        for (int frame = 0; frame < 30; ++frame) world.step(kFrame);
        worst = std::max(worst, double((turning() - first).length() / first.length()));
        spun = std::max(spun, double((world.bodies()[0].angularMomentum - spin).length()));
    }
    CHECK(spun > 1, "трение шаров не раскрутило: %.3g кг·м²/с", spun);
    CHECK(worst < 1e-6, "момент импульса пары шаров ушёл на долю %.3g", worst);
}

// Кусок собирают заново, когда сошлась новая точка: от прежней сборки ничего не остаётся.
void buildsAnew() {
    Dice dice;
    ConeSystem once;
    fillIsland(once, dice);
    ConeSystem twice = once;
    once.build(Real(1) / 120), twice.build(Real(1) / 120), twice.build(Real(1) / 120);
    for (size_t i = 0; i < once.points.size(); ++i)
        CHECK(!std::memcmp(&once.points[i].massShare, &twice.points[i].massShare, sizeof(Lanes)),
              "запись %d: доля массы после второй сборки другая", int(i));
}

// Рядом с телом, но не касаясь его, в невесомости: крутящийся шар никто не трогает, и момент импульса — прежний до
// бита.
void nearbyBodySpins() {
    World world;
    world.method = StepMethod::Realtime, world.gravity = {};
    for (const Real x : {Real(0), Real(0.21)}) world.addBody(Body::sphere(0.1, 1000, {x, 0, 0}));
    const Vector3 spin = world.body(BodyId(1)).angularMomentum = {0.02, 0.1, -0.05};
    for (int frame = 0; frame < 30; ++frame) world.step(kFrame);
    const double lost = double((world.body(BodyId(1)).angularMomentum - spin).length() / spin.length());
    CHECK(lost < 1e-6, "шар в сантиметре от соседа потерял долю момента импульса %.3g", lost);
}

// Удар за один кадр проходит весь ряд: четыре бруска на гладком полу с зазорами, движется первый. Тел, до которых он
// дойдёт только через соседей, в начале кадра ничто не выдаёт: остров решается кусками, и сходятся они уже после
// решения. Удар неупругий: дальше все едут вместе.
void strikeRunsAlongRow() {
    constexpr Real kHalf = Real(0.1), kGap = Real(0.005), kSpeed = 5;
    World world = stepM(0, {0, Real(-9.81), 0});
    for (int k = 0; k < 4; ++k) {
        Body block = Body::box({kHalf, kHalf, kHalf}, 1000, {(2 * kHalf + kGap) * Real(k), kHalf, 0});
        block.friction = 0;
        world.addBody(block);
    }
    for (int frame = 0; frame < 10; ++frame) world.step(kFrame);
    Body& first = world.body(BodyId(1));
    first.linearMomentum = (1 / first.mass.inverseMass) * Vector3{kSpeed, 0, 0};
    world.step(kFrame);
    double uneven = 0, deepest = 0;
    for (size_t k = 1; k <= 4; ++k) {
        uneven = std::max(uneven, double((world.bodies()[k].linearVelocity() - Vector3{kSpeed / 4, 0, 0}).length()));
        if (k > 1)
            deepest = std::max(deepest,
                               double(2 * kHalf - (world.bodies()[k].position.x - world.bodies()[k - 1].position.x)));
    }
    CHECK(uneven < 1e-4, "после удара скорость бруска в ряду врёт на %.3g м/с", uneven);
    CHECK(deepest < 1e-5, "бруски ряда вошли друг в друга на %.3g м", deepest);
}

// Восемь тел слетаются в невесомости: сумма импульсов и момент остаются, энергия только убывает.
void conservation() {
    Dice dice;
    World world;
    world.method = StepMethod::Realtime, world.gravity = {};
    for (int i = 0; i < 8; ++i) {
        const Vector3 at{Real(i % 2) - Real(0.5), Real(i / 2 % 2) - Real(0.5), Real(i / 4) - Real(0.5)};
        Body body = i % 3 == 0   ? Body::sphere(0.15, 1000, at)
                    : i % 3 == 1 ? Body::box({0.15, 0.1, 0.2}, 800, at)
                                 : Body::capsule(0.15, 0.08, 1500, at);
        body.orientation = Quaternion::fromRotationVector(dice.inCube(2));
        body.linearMomentum = (1 / body.mass.inverseMass) * (Real(-3) * at + dice.inCube(0.5));
        body.angularMomentum = body.mass.inverseMass > 0 ? (Real(0.02) / body.mass.inverseMass) * dice.inCube(3)
                                                         : Vector3{};
        world.addBody(body);
    }
    struct Sums {
        Vector3 linear, angular;
        double energy = 0, scale = 0;
    };
    const auto measure = [&] {
        Sums sums;
        for (const Body& body : world.bodies()) {
            sums.linear += body.linearMomentum,
                sums.angular += body.position.cross(body.linearMomentum) + body.angularMomentum;
            sums.energy += double(body.linearMomentum.dot(body.linearVelocity()) +
                                  body.angularMomentum.dot(body.angularVelocity())) /
                           2;
            sums.scale += double(body.linearMomentum.length());
        }
        return sums;
    };
    const Sums first = measure();
    Sums last = first;
    double gained = 0;
    int touched = 0;
    for (int frame = 0; frame < 90; ++frame) {
        world.step(kFrame);
        const Sums now = measure();
        gained = std::max(gained, now.energy - last.energy), last = now,
        touched += StepObserver::realtimeStep(world).solvedContacts() > 0;
    }
    CHECK(touched > 10, "тела не встретились");
    CHECK(double((last.linear - first.linear).length()) < 1e-5 * first.scale,
          "импульс ушёл на %.3g от суммы импульсов тел", double((last.linear - first.linear).length()) / first.scale);
    // На 40 таких разлётах уходило до 3,1e-3 м: решение даёт 1e-8, остальное — гироскоп отдельно от сдвига,
    // раздвигание, остановка быстрых тел.
    CHECK(double((last.angular - first.angular).length()) < 4e-3 * first.scale,
          "момент импульса ушёл на %.3g м от суммы импульсов тел",
          double((last.angular - first.angular).length()) / first.scale);
    CHECK(gained < 1e-5 * first.energy, "энергия выросла за кадр на %.3g от начальной", gained / first.energy);
}

// Энергия движения и высоты всех тел, Дж.
double energyOf(const World& world) {
    double sum = 0;
    for (const Body& body : world.bodies())
        if (!body.hasInfiniteMass())
            sum += double(kineticEnergyOf(body)) - double(world.gravity.dot(body.position) / body.mass.inverseMass);
    return sum;
}

// Цепь из торов садится на верхнее звено. Сцена переходит в себя при x → −x и z → −z, поэтому у точного движения
// меняются только высоты (симметричная критичность, Palais 1979): звено k падает на 0,02 k м и встаёт. Положение это —
// седло, и округление его не держит: вбок уходит погрешность удара, доли миллиметра. Решатель, который отдавал цепи
// энергию касаний, качал её в 25 раз быстрее. Толчок kick, м/с, симметрию снимает, но энергии висящей цепи взяться
// по-прежнему неоткуда. Ответ — наибольшая её прибавка, Дж.
double chainComesToRest(Real kick, Dice& dice) {
    constexpr int kLinks = 6, kLanded = 15;                 // последнее звено встаёт в 0,156 с — на 10-м кадре
    constexpr Real kApart = Real(0.3), kHangs = Real(0.32); // м между центрами: в начале и в покое, 2 (0,2 − 0,04)
    World world;
    world.method = StepMethod::Realtime;
    const Real half = kp::sqrt(Real(0.5));
    for (int k = 0; k <= kLinks; ++k) {
        Body link = CompoundBodyBuilder::torus(Real(0.2), Real(0.04), k ? 2000 : 0, {}, 32, 16);
        link.orientation = (k % 2 ? Quaternion{half, 0, 0, half} : Quaternion{half, half, 0, 0}) * link.orientation;
        link.position = {0, 3 - kApart * Real(k), 0};
        if (k && kick > 0) link.linearMomentum = (1 / link.mass.inverseMass) * dice.inCube(kick);
        world.addBody(link);
    }
    double least = std::numeric_limits<double>::infinity(), gained = 0;
    for (int frame = 0; frame < 180; ++frame) {
        world.step(kFrame);
        if (frame < kLanded) continue;
        const double now = energyOf(world);
        gained = std::max(gained, now - least), least = std::min(least, now);
    }
    for (int k = 1; k <= kLinks && kick == 0; ++k) {
        const Body& link = world.bodies()[size_t(k)];
        CHECK_NEAR(double(link.position.y), double(3 - kHangs * Real(k)), 2e-4 * k);
        CHECK(double(kp::abs(link.position.x) + kp::abs(link.position.z)) < 1e-3, "звено %d ушло вбок на %.3g м", k,
              double(kp::abs(link.position.x) + kp::abs(link.position.z)));
        CHECK(double(link.linearVelocity().length() + link.angularVelocity().length()) < 0.1,
              "звено %d движется: %.3g м/с, %.3g рад/с", k, double(link.linearVelocity().length()),
              double(link.angularVelocity().length()));
    }
    return gained;
}

// Середина девяти начал: у решателя, который отдавал энергию касаний цепи, она была 2,4–3,5 мДж. На 48 началах она
// сейчас 0,3–0,7, а у девяти гуляет до 1,3; отдельные начала и толчок 20 мм/с набирают больше — это погрешность шага:
// при вдвое меньшем её впятеро меньше.
void chainGainsNoEnergy(Real kick) {
    Dice dice;
    std::array<double, 9> gained;
    for (double& each : gained) each = chainComesToRest(kick, dice);
    std::sort(gained.begin(), gained.end());
    CHECK(gained[4] < 2e-3, "толчок %g м/с: висящая цепь набрала %.3g Дж", double(kick), gained[4]);
}

// Столбик падает с зазорами. Куб k летит свободно, пока не закроются k + 1 зазоров под ним, и встаёт: точный ответ для
// всех высот. Верхний садится через √(2 · 400 · 0,01 / g) = 0,903 с — на 55-м кадре. Кривая укладка высот не меняет, а
// падает от неё столбик, вес которого до пола не дошёл. Осадка касания растёт с весом над ним, а всего столбика — с
// квадратом высоты.
void tallColumnLands(int cubes, Real aside, Real turn) {
    constexpr Real kHalf = Real(0.1), kGap = Real(0.01);
    const int frames = int(60 * std::sqrt(2 * cubes * double(kGap) / 9.81)) + 35; // после посадки — полсекунды
    World world;
    world.method = StepMethod::Realtime;
    world.addBody(Body::box({5, 0.5, 5}, 0, {0, -0.5, 0}));
    Dice dice;
    for (int k = 0; k < cubes; ++k) {
        const Vector3 off = dice.inCube(aside);
        Body cube = Body::box({kHalf, kHalf, kHalf}, 1000, {off.x, kHalf + kGap + (2 * kHalf + kGap) * Real(k), off.z});
        cube.orientation = Quaternion::fromRotationVector({0, dice.between(-turn, turn), 0});
        world.addBody(cube);
    }
    double worst = 0, sideways = 0;
    for (int frame = 1; frame <= frames; ++frame) {
        world.step(kFrame);
        const Real time = kFrame * Real(frame), fallen = -world.gravity.y * time * time / 2;
        for (int k = 0; k < cubes; ++k) {
            const Vector3 at = world.bodies()[size_t(k + 1)].position;
            worst = std::max(worst, std::fabs(double(at.y - (kHalf + 2 * kHalf * Real(k) +
                                                             std::max(Real(0), kGap * Real(k + 1) - fallen)))));
            sideways = std::max(sideways, std::hypot(double(at.x), double(at.z)));
        }
    }
    CHECK(worst < 1.25e-8 * cubes * cubes, "столбик из %d, сдвиг %g м: высота куба врёт на %.3g м", cubes,
          double(aside), worst);
    CHECK(sideways < 2 * double(aside) + 1e-9, "столбик из %d, сдвиг %g м: куб ушёл вбок на %.3g м", cubes,
          double(aside), sideways);
}

// Кубы стопкой на полу; half — половина ребра, м.
World pillar(int cubes, Real half) {
    World world;
    world.method = StepMethod::Realtime;
    world.addBody(Body::box({5, 0.5, 5}, 0, {0, -0.5, 0}));
    for (int k = 0; k < cubes; ++k) world.addBody(Body::box({half, half, half}, 64, {0, half + 2 * half * Real(k), 0}));
    return world;
}

// Столбик, который за что-то держится, решают проходы, и одни они его раскачивали: он гнулся, как прут, и энергия
// прибывала. Привязь здесь тянет с силой в миллионную долю ньютона, но отдаёт остров проходам. Толчок закачал бы
// сплошной столбик целиком на kShare угла опрокидывания; к последней четверти, по Хаузнеру (1963), от размаха осталось
// бы 0,56.
void pillarRocksDown() {
    constexpr int kCubes = 20, kRest = 60, kQuarter = 150;
    constexpr Real kHalf = Real(0.125), kShare = Real(0.35);
    World world = pillar(kCubes, kHalf);
    for (size_t b = 1; b <= size_t(kCubes); ++b)
        world.body(BodyId(int(b))).linearDamping = world.body(BodyId(int(b))).angularDamping = Real(0.1);
    const Vector3 top = world.bodies().back().position;
    world.settings.conePoints = 1;
    for (int frame = 0; frame < kRest; ++frame) world.step(kFrame);

    const double tip = std::atan(1.0 / kCubes), reach = std::hypot(double(kHalf), double(kHalf) * kCubes);
    const Vector3 spin{0, 0,
                       -Real(std::sqrt(1.5 * 9.81 / reach * (std::cos(tip * double(1 - kShare)) - std::cos(tip))))},
        edge{kHalf, 0, 0};
    for (int k = 1; k <= kCubes; ++k) {
        Body& cube = world.body(BodyId(k));
        const Vector3 give = cube.mass.inverseInertia;
        cube.linearMomentum = (1 / cube.mass.inverseMass) * spin.cross(cube.position - edge),
        cube.angularMomentum = {0, 0, spin.z / give.z};
    }
    double least = energyOf(world), gained = 0, first = 0, last = 0; // размахи верха в первой и последней четверти, м
    for (int frame = 0; frame < 4 * kQuarter; ++frame) {
        world.step(kFrame);
        const double now = energyOf(world), aside = std::fabs(double(world.bodies().back().position.x - top.x));
        gained = std::max(gained, now - least), least = std::min(least, now);
        if (frame < kQuarter) first = std::max(first, aside);
        if (frame >= 3 * kQuarter) last = std::max(last, aside);
    }
    CHECK(first > 0.05 && last < 0.65 * first, "столбик среди проходов качается: %.3g м, под конец %.3g м", first,
          last);
    CHECK(gained < 1e-3, "столбик среди проходов набрал %.3g Дж", gained);
    CHECK_NEAR(double(world.bodies().back().position.y), double(top.y),
               1.1e-4 * kCubes); // глубина, которую касание не раздвигает
}

// Столбик, который стоит, решается точно; который уже не устоит — проходами: точность ему ни к чему, а кадр дорожает в
// несколько раз. Все кубы получают одну скорость: точка захвата уходит от оси на v √(4 h / 3 g), 1 м/с — почти на метр,
// далеко за подошву.
void fallingPillarIsLetGo() {
    World world = pillar(60, Real(0.1));
    for (int frame = 0; frame < 10; ++frame) world.step(kFrame);
    const RealtimeStep& step = StepObserver::realtimeStep(world);
    CHECK(step.wideContacts() == 0, "стоящий столбик: проходам отдано касаний %d", step.wideContacts());

    for (int k = 2; k <= 60; ++k) world.body(BodyId(k)).linearMomentum.x = 1 / world.body(BodyId(k)).mass.inverseMass;
    for (int frame = 0; frame < 6; ++frame) world.step(kFrame);
    CHECK(2 * step.wideContacts() > step.solvedContacts(), "рушащийся столбик: проходам отдано %d касаний из %d",
          step.wideContacts(), step.solvedContacts());
}

// Столбик у проходов едет на ведомой площадке против ветра: тормозит его только воздух, c v = 0,5 м/с², а сплошной
// столбик опрокинули бы g / 12 = 0,82. Сопротивление, взятое и в блоке, и в общем подшаге, было бы вдвое больше и
// уронило бы его.
void pillarRidesAgainstWind() {
    constexpr int kCubes = 12, kFrames = 150;
    constexpr Real kHalf = Real(0.125), kSpeed = 1, kDrag = Real(0.5);
    World world;
    world.method = StepMethod::Realtime, world.sleeping = false;
    world.addBody(Body::box({5, 0.5, 5}, 0, {0, -0.5, 0}));
    world.body(BodyId(0)).drivenVelocity = {kSpeed, 0, 0};
    for (int k = 0; k < kCubes; ++k) {
        Body cube = Body::box({kHalf, kHalf, kHalf}, 64, {0, kHalf + 2 * kHalf * Real(k), 0});
        cube.linearDamping = cube.angularDamping = kDrag, cube.linearMomentum.x = kSpeed / cube.mass.inverseMass;
        world.addBody(cube);
    }
    const Vector3 top = world.bodies().back().position;
    world.settings.conePoints = 1;
    for (int frame = 0; frame < kFrames; ++frame) world.step(kFrame);
    const Vector3 now = world.bodies().back().position;
    CHECK_NEAR(double(now.x), double(kSpeed * kFrame * kFrames), 5e-3);
    CHECK_NEAR(double(now.y), double(top.y), 1.1e-4 * kCubes);
}

// Столбик стоит на площадке, и она рывком едет вверх: нижний куб, у которого есть отскок, отлетает от неё, а не едет с
// ней.
void pillarBounces() {
    constexpr int kCubes = 12;
    constexpr Real kHalf = Real(0.125), kJerk = 3;
    World world = pillar(kCubes, kHalf);
    world.body(BodyId(1)).restitution = Real(0.5);
    for (int frame = 0; frame < 30; ++frame) world.step(kFrame);
    world.body(BodyId(0)).drivenVelocity = {0, kJerk, 0};
    world.step(kFrame);
    CHECK(double(world.body(BodyId(1)).linearVelocity().y) > 1.1 * double(kJerk),
          "нижний куб столбика не отскочил: %.3g м/с", double(world.body(BodyId(1)).linearVelocity().y));
}

// Сила трения площадки, которую точки могут удержать, раскладывается по ним без потерь: иначе стоящий остров каждый
// кадр теряет равновесие.
void gripKeepsForce() {
    Dice dice;
    double lost = 0, over = 0;
    for (int round = 0; round < 20000; ++round) {
        Lanes load{}, y{}, z{}, pullY{}, pullZ{};
        const Real friction = dice.between(Real(0.1), 1);
        for (int k = 0; k < 2 + round % 3; ++k) {
            load[k] = dice.between(Real(0.01), 1), y[k] = dice.between(-1, 1), z[k] = dice.between(-1, 1);
            const Vector3 pull = dice.inCube(1);
            const Real most = Real(0.98) * friction * load[k] /
                              std::max(Real(1), kp::sqrt(pull.y * pull.y + pull.z * pull.z));
            pullY[k] = most * pull.y, pullZ[k] = most * pull.z;
        }
        const Real total = sum(load);
        const Lanes share = load * (1 / total), atY = y - sum(share * y), atZ = z - sum(share * z);
        const FrictionImpulse grip{sum(pullY), sum(pullZ), sum(atY * pullZ - atZ * pullY)};
        const FrictionReply reply = spreadFriction({share, atY, atZ, friction * total, true}, grip);
        const double limit = double(friction * total);
        lost = std::max({lost, double(kp::abs(sum(reply.y) - grip.y)) / limit,
                         double(kp::abs(sum(reply.z) - grip.z)) / limit,
                         double(kp::abs(sum(atY * reply.z - atZ * reply.y) - grip.twist)) / limit});
        over = std::max(over, double(largest(root(reply.y * reply.y + reply.z * reply.z) - friction * load)) / limit);
    }
    CHECK(lost < 2e-6, "раскладка трения потеряла %.3g предела", lost);
    CHECK(over < 1e-12, "точка вышла за предел на %.3g", over);
}

// Три ведра падают одно в другое: упавшее не подпрыгивает, а вставшие стоят — покой повторяет сам себя вместе с поиском
// касаний.
void nestedBucketsRest() {
    for (int round = 0; round < 4; ++round) {
        World world;
        world.method = StepMethod::Realtime, world.sleeping = false;
        world.addBody(Body::box({5, 0.5, 5}, 0, {0, -0.5, 0}));
        Dice dice;
        for (int skip = 0; skip < 7 * round; ++skip) dice.between(0, 1);
        for (int k = 0; k < 3; ++k) {
            Body bucket = CompoundBodyBuilder::bucket(Real(0.15), Real(0.2), Real(0.3), Real(0.01), 800,
                                                      {0, Real(0.5) * Real(k), 0});
            bucket.linearMomentum = (1 / bucket.mass.inverseMass) * dice.inCube(Real(1e-3));
            world.addBody(bucket);
        }
        double fastest = 0;
        for (int frame = 0; frame < 240; ++frame) {
            world.step(kFrame);
            if (frame < 180) continue;
            for (const Body& body : world.bodies())
                fastest = std::max(fastest, double(body.linearVelocity().length() + body.angularVelocity().length()));
        }
        CHECK(fastest == 0, "вёдра, начало %d: на четвёртой секунде движутся, %.3g м/с и рад/с", round, fastest);
    }
}

} // namespace

void coneSolverTests() {
    matrixSolvesBlocks(6, 1);
    matrixSolvesBlocks(2, 1e6);
    eliminationTakesLeastConnected();
    roundSolvesItsProblem(), loneBodyObeysCoulomb(), strikeObeysCoulomb(), recordsSplitFreely(), coastKeepsImpulses(),
        buildsAnew();
    slope(), tipping(), heavyOnLight(4096, 1, 1e-5), obliqueStrike(), nearbyBodySpins(), strikeRunsAlongRow();
    conservation();
    for (int cubes = 1; cubes <= 3; ++cubes) heavyOnLight(1, cubes, 1e-3);
    for (const double mass : {60, 200, 1000}) heavyOnManyColumns(mass);
    cubesLandOneByOne(20, 32);
    for (const int substeps : {8, 16, 32, 40}) cubesLandOneByOne(25, substeps);
    Dice turns;
    for (int fall = 0; fall < 6; ++fall) turnedCubesPileUp(turns);
    fallingColumnKeepsMoving();
    gripKeepsForce(), nestedBucketsRest();
    Dice dice;
    chainComesToRest(0, dice);
    for (const Real kick : {Real(1e-3), Real(1e-2)}) chainGainsNoEnergy(kick);
    tallColumnLands(400, 0, 0), tallColumnLands(400, Real(1e-3), Real(0.02)),
        tallColumnLands(1000, Real(1e-3), Real(0.02));
    pillarRocksDown(), pillarRidesAgainstWind(), pillarBounces(), fallingPillarIsLetGo();
}
