#include "Check.hpp"
#include "scenes/RackDrive.hpp"
#include "scenes/RigidRod.hpp"
#include "world/WorldJoints.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>

using namespace kp;
namespace {
Vector3 totalAngular(const Body& a, const Body& b) {
    return a.position.cross(a.linearMomentum) + a.angularMomentum + b.position.cross(b.linearMomentum) +
           b.angularMomentum;
}

void rotatingRod(bool fast) {
    World w = rigid_rod::build();
    w.method = fast ? StepMethod::Realtime : StepMethod::Exact;
    const Body& a = w.body(BodyId(0));
    const Body& b = w.body(BodyId(1));
    const Vector3 p0 = a.linearMomentum + b.linearMomentum, l0 = totalAngular(a, b);
    Real gap = 0, momentum = 0, angular = 0;
    for (int i = 0; i < 120; ++i) {
        w.step(Real(1) / 120);
        CHECK(!w.report().stalled && w.report().unfinished == 0, "rigid rod did not finish frame %d", i + 1);
        gap = std::max(gap, std::abs((b.position - a.position).length() - rigid_rod::length));
        momentum = std::max(momentum, (a.linearMomentum + b.linearMomentum - p0).length());
        angular = std::max(angular, (totalAngular(a, b) - l0).length());
    }
    std::printf("rod,fast=%d,max_length_m=%.12g,max_P_Ns=%.12g,max_L_Nms=%.12g\n", int(fast), gap, momentum, angular);
    CHECK_NEAR(gap, 0, 5e-4);
    CHECK_NEAR(momentum, 0, 1e-9);
    CHECK_NEAR(angular, 0, fast ? 1e-8 : 1e-9);
}

void reversingRack(bool fast) {
    World w = rack_drive::build();
    w.method = fast ? StepMethod::Realtime : StepMethod::Exact;
    const Real dt = Real(1) / 120;
    Real peak = 0, quarter = 0;
    for (int i = 0; i < 120; ++i) {
        rack_drive::drive(w, i * dt);
        w.step(dt);
        CHECK(!w.report().stalled && w.report().unfinished == 0, "rack did not finish frame %d", i + 1);
        const Real t = (i + 1) * dt;
        const Real expected = rack_drive::radius * kPi * std::min(t, 1 - t);
        const Real measured = w.body(rack_drive::rack).position.x;
        peak = std::max(peak, std::abs(measured - expected));
        if (i == 59) quarter = measured;
    }
    std::printf("rack,fast=%d,quarter_m=%.12g,return_m=%.12g,max_error_m=%.12g\n", int(fast), quarter,
                w.body(rack_drive::rack).position.x, peak);
    CHECK_NEAR(peak, 0, 5e-4);
}

// Цепь из десяти звеньев, последнее в сто раз тяжелее, висит почти прямо: сил, прибавляющих энергию, нет.
void hangingChainStaysCalm(Real bendDegrees) {
    constexpr int kLinks = 10;
    constexpr Real kLinkLength = 0.2, kGravity = 9.81, kMostGrowth = 1.1;
    World w;
    w.method = StepMethod::Realtime;
    w.sleeping = false;
    BodyId previous = w.addBody(Body::box({.05, .05, .05}, 0, {}));
    Vector3 joint;
    for (int i = 0; i < kLinks; ++i) {
        const Quaternion turn = Quaternion::fromRotationVector(
            {0, 0, (i % 2 ? 1 : -1) * bendDegrees * kPi / 180 - kPi / 2});
        const Vector3 along = turn.rotate({kLinkLength, 0, 0});
        Body link = Body::box({kLinkLength / 2, .03, .03}, i == kLinks - 1 ? 100000 : 1000, joint + Real(.5) * along);
        link.orientation = turn;
        const BodyId id = w.addBody(link);
        addHinge(w, previous, id, joint, {0, 0, 1});
        previous = id;
        joint = joint + along;
    }
    const auto energy = [&] { // Дж, над прямой висящей цепью
        Real sum = 0;
        for (int i = 1; i <= kLinks; ++i) {
            const Body& body = w.body(BodyId(i));
            const Real lowest = -kLinkLength * (Real(i) - Real(.5));
            sum += kineticEnergyOf(body) + kGravity * (body.position.y - lowest) / body.mass.inverseMass;
        }
        return sum;
    };
    const Real start = energy();
    Real most = start;
    for (int frame = 0; frame < 720; ++frame) {
        w.step(Real(1) / 60);
        most = std::max(most, energy());
    }
    std::printf("hanging chain,bend=%g,start_J=%.3g,most_J=%.3g\n", double(bendDegrees), double(start), double(most));
    CHECK(most < kMostGrowth * start, "chain gained energy: %.3g J from %.3g J", double(most), double(start));
}

// Цепь из десяти звеньев с грузом висит на тяжёлой тележке, которая ходит по рельсу без трения, и падает почти из
// горизонтали. Из-за рельса её считает решатель касаний. Потерять или прибавить энергию ей нечем.
void swungChainKeepsEnergy(Real loadRatio) {
    constexpr int kLinks = 10;
    constexpr Real kLinkLength = 0.2, kLinkMass = 0.32, kGravity = 9.81, kMostError = 0.02;
    World w;
    w.method = StepMethod::Realtime;
    w.sleeping = false;
    const BodyId rail = w.addBody(Body::box({.05, .05, .05}, 0, {}));
    BodyId previous = w.addBody(Body::box({.5, .5, .5}, 1000, {}));
    w.body(rail).filter.group = w.body(previous).filter.group = 1;
    addSlider(w, rail, previous, {}, {1, 0, 0});
    const Quaternion turn = Quaternion::fromRotationVector({0, 0, Real(-2) * kPi / 180});
    const Vector3 along = turn.rotate({kLinkLength, 0, 0});
    for (int i = 0; i <= kLinks; ++i) {
        const Vector3 joint = Real(i) * along;
        Body link = i < kLinks ? Body::box({.1, .02, .02}, 1000, joint + Real(.5) * along)
                               : Body::box({.1, .1, .1}, loadRatio * kLinkMass / .008, joint + Real(.5) * along);
        link.orientation = turn;
        link.filter.group = 1;
        const BodyId id = w.addBody(link);
        addBallJoint(w, previous, id, joint);
        previous = id;
    }
    const auto energy = [&] {
        Real sum = 0;
        for (const Body& body : w.bodies())
            if (!body.hasInfiniteMass())
                sum += kineticEnergyOf(body) + kGravity * body.position.y / body.mass.inverseMass;
        return sum;
    };
    const Real start = energy(), scale = loadRatio * kLinkMass * kGravity * kLinks * kLinkLength;
    Real worst = 0;
    for (int frame = 0; frame < 600; ++frame) {
        w.step(Real(1) / 60);
        worst = std::max(worst, std::abs(energy() - start) / scale);
    }
    std::printf("swung chain,load_ratio=%g,worst_energy_error=%.3g\n", double(loadRatio), double(worst));
    CHECK(worst < kMostError, "swung chain energy error %.3g", double(worst));
}

// Цепь из десяти звеньев на шарнирах, последнее в loadRatio раз тяжелее, отпущена из горизонтали. seed чуть меняет
// тяжесть: движение хаотично, и это даёт другую траекторию.
struct FoldingChain {
    World world;
    Real gravity{};
    Real scale{}; // Дж: вес на высоте падения до вертикали

    FoldingChain(Real loadRatio, int seed, bool collides) {
        constexpr int kLinks = 10;
        constexpr Real kLinkMass = 0.72;
        gravity = 9.81 * (1 + Real(1e-6) * seed);
        world.method = StepMethod::Realtime;
        world.sleeping = false;
        world.gravity = {0, -gravity, 0};
        BodyId previous = world.addBody(Body{});
        for (int i = 0; i < kLinks; ++i) {
            const Real ratio = i + 1 < kLinks ? 1 : loadRatio, middle = Real(.2) * i + Real(.1);
            Body link = Body::box({.1, .03, .03}, 1000 * ratio, {middle, 0, 0});
            link.friction = 0;
            if (!collides) link.filter.group = 1;
            const BodyId id = world.addBody(link);
            addHinge(world, previous, id, {Real(.2) * i, 0, 0}, {0, 0, 1});
            scale += ratio * kLinkMass * gravity * middle;
            previous = id;
        }
    }

    // Доля scale, потерянная за frames кадров: в начале энергия — ноль.
    Real lossAfter(int frames) {
        for (int frame = 0; frame < frames; ++frame) world.step(Real(1) / 60);
        Real energy = 0;
        for (const Body& body : world.bodies())
            if (!body.hasInfiniteMass())
                energy += kineticEnergyOf(body) + gravity * body.position.y / body.mass.inverseMass;
        return -energy / scale;
    }
};

// Звенья складывающейся цепи бьют друг друга без отскока. Верная потеря — из независимого расчёта в углах звеньев
// (Рунге — Кутта, шаг 4e-5 с, удар — проекция скоростей в метрике энергии): 56,8 ± 1,5 % за 30 с. Сравнивается среднее.
void foldingChainLosesEnergyInCollisions() {
    constexpr int kStarts = 6;
    constexpr Real kTrueLoss = 0.568, kMostError = 0.12;
    Real loss = 0;
    for (int seed = 0; seed < kStarts; ++seed) loss += FoldingChain(10, seed, true).lossAfter(1800) / kStarts;
    std::printf("folding chain,energy_loss=%.3g,true_loss=%.3g\n", double(loss), double(kTrueLoss));
    CHECK(std::abs(loss - kTrueLoss) < kMostError, "folding chain lost %.3g, not %.3g", double(loss),
          double(kTrueLoss));
}

// Груз в тысячу раз тяжелее звена, ударов нет: терять энергию нечем. На хлёсте метод Ньютона (MidpointPush) расходился,
// и скорости становились не числами.
void whippingChainStaysFinite() {
    constexpr Real kMostError = 0.03;
    Real worst = 0;
    for (const int seed : {1, 7, 18}) {
        const Real loss = std::abs(FoldingChain(1000, seed, false).lossAfter(900));
        if (!(loss < worst)) worst = loss;
    }
    std::printf("whipping chain,worst_energy_error=%.3g\n", double(worst));
    CHECK(worst < kMostError, "whipping chain energy error %.3g", double(worst));
}

// Груз в сто раз тяжелее звена, точка которого идёт по кривой-чаше: трения нет, и до концов кривой груз не доходит.
// Решатель не успевал свести лёгкое звено с кривой (1,1 м/с), и груз терял 30 % энергии.
void heavyLoadKeepsEnergyOnPath() {
    constexpr Real kGravity = 9.81, kLoad = 100, kMostError = 0.03;
    World w;
    w.method = StepMethod::Realtime;
    w.sleeping = false;
    w.gravity = {0, -kGravity, 0};
    const Vector3 start{.8, -.3, 0};
    const std::vector<Vector3> bowl{{-1.2, .4, 0}, {-.8, -.3, 0}, {0, -.8, 0}, start, {1.2, .4, 0}};
    const BodyId base = w.addBody(Body{});
    const BodyId link = w.addBody(Body::box({.05, .05, .05}, 1000, {.2, 0, 0}));
    const BodyId load = w.addBody(Body::box({.1, .1, .1}, kLoad / Real(.008), {.5, 0, 0}));
    addPathJoint(w, base, link, start, bowl);
    addWeld(w, link, load, {.35, 0, 0});
    Real first = 0, fastest = 0, worst = 0;
    for (int frame = 0; frame <= 600; ++frame) {
        Real kinetic = 0, height = 0;
        for (const Body& body : w.bodies())
            if (!body.hasInfiniteMass())
                kinetic += kineticEnergyOf(body), height += body.position.y / body.mass.inverseMass;
        const Real energy = kinetic + kGravity * height;
        if (frame == 0) first = energy;
        fastest = std::max(fastest, kinetic);
        worst = std::max(worst, std::abs(energy - first));
        w.step(Real(1) / 60);
    }
    std::printf("load on path,worst_energy_error=%.3g\n", double(worst / fastest));
    CHECK(worst < kMostError * fastest, "load on path: energy error %.3g", double(worst / fastest));
}

// Без сил у сферы постоянны v и ω. Независимо измеряем производные длины по трём позам произвольных анкеров.
void rodAnchorDerivatives() {
    World w;
    const auto a = w.addBody(Body::sphere(.2, 1000, {1, 2, 3}));
    const auto b = w.addBody(Body::sphere(.3, 800, {2, 1, 4}));
    const Vector3 va{.2, -.1, .3}, vb{-.4, .2, .1}, wa{.4, .7, -.3}, wb{.8, -.3, .2};
    const Vector3 armA{.1, .05, -.12}, armB{-.05, .02, .12};
    const Body& left = w.body(a);
    const Body& right = w.body(b);
    w.body(a).linearMomentum = (1 / left.mass.inverseMass) * va;
    w.body(b).linearMomentum = (1 / right.mass.inverseMass) * vb;
    w.body(a).angularMomentum = (1 / left.mass.inverseInertia.x) * wa;
    w.body(b).angularMomentum = (1 / right.mass.inverseInertia.x) * wb;
    const auto& rod = addDistance(w, a, left.position + armA, b, right.position + armB);
    const auto row = rod.bonds(w.bodies(), w.bodies()).front();
    const auto distanceAt = [&](Real t) {
        const Vector3 pa = left.position + t * va + Quaternion::fromRotationVector(t * wa).rotate(armA);
        const Vector3 pb = right.position + t * vb + Quaternion::fromRotationVector(t * wb).rotate(armB);
        return (pb - pa).length();
    };
    constexpr Real dt = 1e-4;
    const Real derivative = row.linear.dot(vb - va) + row.angularB.dot(wb) - row.angularA.dot(wa);
    CHECK_NEAR(derivative, (distanceAt(dt) - distanceAt(-dt)) / (2 * dt), 1e-8);
    CHECK_NEAR(row.drift, (distanceAt(dt) - 2 * distanceAt(0) + distanceAt(-dt)) / (dt * dt), 1e-6);
    w.body(b).position = left.position + armA - armB;
    const auto collapsed = rod.bonds(w.bodies(), w.bodies()).front();
    CHECK(std::isfinite(collapsed.drift) && std::isfinite(collapsed.error), "finite row for collapsed anchors");
    CHECK_NEAR(collapsed.error, -rod.length(), 1e-12);
}

template<class Create> bool rejected(Create create) {
    try {
        create();
    } catch (const std::invalid_argument&) {
        return true;
    }
    return false;
}

void linkageEdges() {
    World w = rack_drive::build();
    auto& rack = w.body(rack_drive::rack);
    auto& pinion = w.body(rack_drive::pinion);
    const auto phase = [&] { return w.joints()[2].bonds(w.bodies(), w.bodies()).front().error; };
    rack.position.x = rack_drive::radius * 12.25 * 2 * kPi + .001;
    pinion.orientation = Quaternion::fromRotationVector((kPi / 2) * rack_drive::shaft);
    CHECK_NEAR(phase(), -.001, 1e-10);
    pinion.orientation = {-pinion.orientation.w, -pinion.orientation.x, -pinion.orientation.y, -pinion.orientation.z};
    CHECK_NEAR(phase(), -.001, 1e-10);
    const auto a = rack_drive::rack, b = rack_drive::pinion;
    CHECK(rejected([&] { addDistance(w, a, {}, b, {}); }), "coincident rod anchors");
    CHECK(rejected([&] { addDistance(w, a, {}, a, {1, 0, 0}); }), "rod attached twice to one body");
    CHECK(rejected([&] { addRackAndPinion(w, a, b, {}, {1, 0, 0}, {1, 0, 0}, .02); }), "parallel rack and shaft");
    CHECK(rejected([&] { addRackAndPinion(w, a, b, {}, {0, 1, 0}, {1, 0, 0}, -1); }), "negative pitch radius");
    CHECK(rejected([&] { addRackAndPinion(w, a, b, {}, {}, {1, 0, 0}, .02); }), "empty shaft axis");
    CHECK(
        rejected([&] { addRackAndPinion(w, a, b, {}, {0, 1, 0}, {1, 0, 0}, std::numeric_limits<Real>::quiet_NaN()); }),
        "non-finite radius");
    CHECK(w.joints().size() == 3, "invalid linkage inserted");
}
} // namespace
void linkageTests() {
    rodAnchorDerivatives();
    linkageEdges();
    for (const Real bend : {2, 4, 8}) hangingChainStaysCalm(bend);
    for (const Real loadRatio : {1, 100, 1000}) swungChainKeepsEnergy(loadRatio);
    foldingChainLosesEnergyInCollisions();
    whippingChainStaysFinite();
    heavyLoadKeepsEnergyOnPath();
    for (bool fast : {false, true}) {
        rotatingRod(fast);
        reversingRack(fast);
    }
}
