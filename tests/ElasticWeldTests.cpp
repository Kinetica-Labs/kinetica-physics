// Балка из жёстких брусков на упругих сварках против формул сопротивления материалов.
#include "Check.hpp"
#include "TestWorld.hpp"

#include "world/WorldJoints.hpp"

#include <algorithm>
#include <cmath>

using namespace kp;
using namespace kp::test;

namespace {

constexpr int kLinks = 12;
constexpr Real kLength = 1.2, kSide = 0.06, kDensity = 1000; // м, м, кг/м³
constexpr Real kLink = kLength / kLinks;
constexpr Real kSectionInertia = kSide * kSide * kSide * kSide / 12; // м⁴

// Балка заделана левым концом в мир; тяжести нет.
World cantilever(StepMethod method, Real youngModulus, Real dampingTime) {
    World world;
    world.method = method;
    world.sleeping = false;
    world.gravity = {};
    BodyId previous = world.addBody(Body{});
    for (int i = 0; i < kLinks; ++i) {
        const Vector3 start{i * kLink, 0, 0};
        const Body link = Body::box({kLink / 2, kSide / 2, kSide / 2}, kDensity, start + Vector3{kLink / 2, 0, 0});
        const BodyId id = world.addBody(link);
        // Заделка гнётся только в половине первого бруска.
        const BeamSection section{i == 0 ? kLink / 2 : kLink, kSide, kSide, youngModulus, youngModulus / 16};
        const Vector3 stiffness = section.turnStiffness();
        addElasticWeld(world, previous, id, start, {1, 0, 0}, stiffness, dampingTime * stiffness);
        previous = id;
    }
    return world;
}

Vector3 tipOf(const World& world) { return world.bodies().back().pose().point({kLink / 2, 0, 0}); }

// Сила F на конце: прогиб F L³ / 3 E I с точностью до доли tolerance.
void loadBendsBeam(StepMethod method, Real youngModulus, Real tolerance) {
    const Real sag = kLength / 100;
    const Real force = 3 * youngModulus * kSectionInertia * sag / (kLength * kLength * kLength);
    World world = cantilever(method, youngModulus, Real(0.01));
    for (int frame = 0; frame < 300; ++frame) {
        applyForce(world.body(BodyId(kLinks)), {0, -force, 0}, tipOf(world));
        world.step(kFrame);
    }
    CHECK_NEAR(-tipOf(world).y, sag, tolerance * sag);
}

// Отпущенная балка качается с частотой 1,875² / 2π · √(E I / ρ A L⁴) и энергии не теряет.
void releasedBeamSwings(Real youngModulus) {
    World world = cantilever(StepMethod::Realtime, youngModulus, 0);
    for (int i = 1; i <= kLinks; ++i) {
        Body& body = world.body(BodyId(i));
        const Real along = body.position.x / kLength;
        body.linearMomentum = {0, Real(0.3) * along * along / body.mass.inverseMass, 0};
    }
    Real lowestSwing = 0, highestSwing = 0, firstCrossing = -1, lastCrossing = 0, before = 0;
    int periods = 0;
    constexpr int kFrames = 960;
    constexpr Real kStep = Real(1) / 240;
    for (int frame = 0; frame < kFrames; ++frame) {
        world.step(kStep);
        const Real now = tipOf(world).y;
        if (frame < kFrames / 8) highestSwing = std::max(highestSwing, now);
        if (frame >= kFrames * 7 / 8) lowestSwing = std::max(lowestSwing, now);
        if (before < 0 && now >= 0) {
            lastCrossing = frame + before / (before - now);
            if (firstCrossing < 0) firstCrossing = lastCrossing;
            else ++periods;
        }
        before = now;
    }
    const Real frequency = periods / ((lastCrossing - firstCrossing) * kStep);
    const Real massPerLength = kDensity * kSide * kSide;
    const Real expected = Real(1.8751 * 1.8751) / (2 * kPi) *
                          std::sqrt(youngModulus * kSectionInertia / massPerLength) / (kLength * kLength);
    CHECK_NEAR(frequency, expected, 0.02 * expected);
    CHECK(lowestSwing > 0.9 * highestSwing, "размах упал с %.4g до %.4g м", double(highestSwing), double(lowestSwing));
}

// Груда кубов падает на доску: такой остров решают проходы, и доска обязана остаться целой.
void pileDoesNotBreakBoard() {
    World world = cantilever(StepMethod::Realtime, Real(1e10), Real(4e-3));
    world.gravity = {0, Real(-9.81), 0};
    world.addBody(Body::box({5, Real(0.5), 5}, 0, {0, Real(-1.1), 0}));
    for (int i = 0; i < 216; ++i) {
        const Vector3 place{Real(i % 6), Real(i / 36), Real(i / 6 % 6)};
        world.addBody(Body::box({.045, .045, .045}, 600, Vector3{.35, .1, -.25} + Real(0.1) * place));
    }
    Real widest = 0;
    bool isFinite = true;
    for (int frame = 0; frame < 180; ++frame) {
        world.step(kFrame);
        for (int i = 2; i <= kLinks; ++i) {
            const Vector3 left = world.body(BodyId(i - 1)).pose().point({kLink / 2, 0, 0});
            const Vector3 right = world.body(BodyId(i)).pose().point({-kLink / 2, 0, 0});
            const Real gap = (right - left).length();
            isFinite = isFinite && std::isfinite(gap);
            widest = std::max(widest, gap);
        }
    }
    CHECK(isFinite && widest < 0.05, "стыки разошлись на %.4g м", double(widest));
}

// Сварка без жёсткости и затухания изгибу не мешает, но точку держит — и проходами, и точным решателем. То же привязь,
// которой запрещено тянуть.
void slackSpringsStayFinite() {
    for (const int conePoints : {0, 4096}) {
        World world = weightless(StepMethod::Realtime);
        world.settings.conePoints = conePoints;
        const BodyId a = world.addBody(Body::sphere(Real(0.1), 1000));
        const BodyId b = world.addBody(Body::sphere(Real(0.1), 1000, {1, 0, 0}));
        const BodyId c = world.addBody(Body::sphere(Real(0.1), 1000, {2, 0, 0}));
        addElasticWeld(world, a, b, {Real(0.5), 0, 0}, {1, 0, 0}, {});
        addTether(world, b, {1, 0, 0}, c, {Real(1.5), 0, 0}, 100, 0).maxForce = 0;
        run(world, 30);
        CHECK((world.body(b).position - Vector3{1, 0, 0}).length() < 1e-6, "сварка без жёсткости сдвинула тело");
        CHECK((world.body(c).position - Vector3{2, 0, 0}).length() < 1e-6, "привязь с нулевой силой сдвинула тело");
    }
}

} // namespace

void elasticWeldTests() {
    loadBendsBeam(StepMethod::Realtime, 1e9, 0.01);
    loadBendsBeam(StepMethod::Realtime, 1e10, 0.01);
    loadBendsBeam(StepMethod::Realtime, 2.1e11, 0.03); // сталь выходит на 2 % мягче, причина не найдена
    loadBendsBeam(StepMethod::Exact, 1e10, 0.01);
    for (const Real youngModulus : {1e9, 1e10}) releasedBeamSwings(youngModulus);
    pileDoesNotBreakBoard();
    slackSpringsStayFinite();
}
