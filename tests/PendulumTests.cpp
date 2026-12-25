// Маятники основного шага за 100 с против формул: период, энергия, висящая цепь в покое.
//
// Эталон — не другой шаг, а формула: период физического маятника с конечным размахом
//   T = 2π √(I / (m g d)) / AGM(1, cos(θ₀/2)),  I = m ((hx² + hy²)/3 + d²),
// энергия сохраняется, цепь в покое не получает энергии. Допуски записаны до прогона в pendulum-notes.md.
#include "Check.h"

#include <collision/PairFinder.h>
#include <world/World.h>
#include <world/WorldJoints.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace {
using namespace kp;

constexpr double kGravity = 9.81;
constexpr double kPiExact = 3.14159265358979323846;
constexpr Real kFrame = Real(1) / 60;
constexpr int kFrames = 6000; // 100 с
constexpr int kBlockFrames = 600; // энергия берётся средней по 10 с: внутри периода она колеблется на десятые доли процента
const Vector3 kPivot{0, 3, 0};

constexpr double kRodHalf = 0.4, kRodThickness = 0.03; // брусок 0,8 × 0,06 × 0,06 м на шарнире у торца

constexpr double kPeriodTolerance = 5e-3; // доля периода
constexpr double kLossLimit = 1e-2;       // доля энергии размаха за 100 с
constexpr double kSpinGrowthLimit = 1e-3; // рост энергии вертушки за 100 с, доля начальной (сейчас до 0,004 %)
constexpr double kRiseLimit = 1e-3;       // превышение начальной энергии средним за 10 с, доля энергии размаха
constexpr double kRippleLimit = 5e-3;     // превышение начальной энергии в любой кадр, доля энергии размаха: колебание схемы
constexpr double kGapLimit = 5e-4;        // м: расхождение точек сочленения за 100 с
constexpr double kChainRiseLimit = 1e-4;  // Дж: рост энергии цепи в покое после первой секунды
constexpr double kChainReboundLimit = 4e-3; // Дж: отскок мягких связей цепи в первую секунду; было 3,55 мДж, не больше прежнего

World makeWorld() {
    World world;
    world.method = StepMethod::Realtime;
    return world;
}

double mass(const Body& body) { return 1 / double(body.mass.inverseMass); }

double mechanicalEnergy(const World& world) {
    double energy = 0;
    for (const Body& body : world.bodies())
        if (!body.isStatic()) energy += double(kineticEnergyOf(body)) - mass(body) * double(world.gravity.dot(body.position));
    return energy;
}

// Брусок, повёрнутый на угол angle от вертикали вокруг шарнира pivot у своего торца.
Body rodAt(double angle, Vector3 pivot) {
    Body rod = Body::box({Real(kRodHalf), Real(kRodThickness), Real(kRodThickness)}, 1000);
    rod.orientation = Quaternion::fromRotationVector({0, 0, Real(angle - kPiExact / 2)});
    rod.position = pivot + Real(kRodHalf) * Vector3{Real(std::sin(angle)), Real(-std::cos(angle)), 0};
    return rod;
}

World singlePendulum(double angle) {
    World world = makeWorld();
    const BodyId base = world.addBody(Body{});
    addHinge(world, base, world.addBody(rodAt(angle, kPivot)), kPivot, {0, 0, 1});
    return world;
}

// Второй брусок висит на конце первого под своим углом.
World doublePendulum(double first, double second) {
    World world = makeWorld();
    const BodyId base = world.addBody(Body{});
    const Body upper = rodAt(first, kPivot);
    const Vector3 elbow = kPivot + Real(2 * kRodHalf) * Vector3{Real(std::sin(first)), Real(-std::cos(first)), 0};
    const BodyId upperId = world.addBody(upper);
    addHinge(world, base, upperId, kPivot, {0, 0, 1});
    addHinge(world, upperId, world.addBody(rodAt(second, elbow)), elbow, {0, 0, 1});
    return world;
}

// Десять звеньев по 0,2 м висят вертикально на шарнирах; тело 0 — неподвижная опора.
World hangingChain() {
    World world = makeWorld();
    BodyId previous = world.addBody(Body{});
    for (int i = 0; i < 10; ++i) {
        const Vector3 joint = kPivot - Vector3{0, Real(0.2 * i), 0};
        const BodyId link = world.addBody(Body::box({0.02, 0.1, 0.02}, 1000, joint - Vector3{0, Real(0.1), 0}));
        addHinge(world, previous, link, joint, {0, 0, 1});
        previous = link;
    }
    return world;
}

// Период физического маятника с размахом amplitude (рад), с: T₀ / AGM(1, cos(θ₀/2)).
double formulaPeriod(double amplitude) {
    const double inertiaRatio = (kRodHalf * kRodHalf + kRodThickness * kRodThickness) / 3 + kRodHalf * kRodHalf;
    double a = 1, g = std::cos(amplitude / 2);
    for (int i = 0; i < 30; ++i) {
        const double mean = (a + g) / 2;
        g = std::sqrt(a * g), a = mean;
    }
    return 2 * kPiExact * std::sqrt(inertiaRatio / (kGravity * kRodHalf)) / a;
}

// Что вышло за 100 с: период по переходам угла через нуль; потеря — начальная энергия минус средняя за последние 10 с;
// рост — наибольшее превышение начальной энергии средней за 10 с; колебание — то же в один кадр. Всё в долях энергии размаха.
struct Swing {
    double period = 0, loss = 0, rise = 0, ripple = 0, gap = 0;
};

// angleOf — угол маятника, рад; swingEnergy — энергия размаха (от нижнего положения), Дж.
template<class Angle> Swing swingFor(World world, double swingEnergy, Angle angleOf) {
    const double start = mechanicalEnergy(world);
    double block = 0;
    Swing swing;
    double last = angleOf(world), first = -1, latest = -1;
    int crossings = 0;
    for (int frame = 0; frame < kFrames; ++frame) {
        world.step(kFrame);
        const double energy = mechanicalEnergy(world), angle = angleOf(world);
        swing.ripple = std::max(swing.ripple, (energy - start) / swingEnergy);
        swing.gap = std::max(swing.gap, double(world.joints().largestError(world.bodies())));
        block += energy / kBlockFrames;
        if ((frame + 1) % kBlockFrames == 0) {
            swing.rise = std::max(swing.rise, (block - start) / swingEnergy);
            swing.loss = (start - block) / swingEnergy;
            block = 0;
        }
        if (last > 0 && angle <= 0) {
            latest = (frame + last / (last - angle)) / 60.0;
            if (first < 0) first = latest;
            ++crossings;
        }
        last = angle;
    }
    if (crossings > 1) swing.period = (latest - first) / (crossings - 1);
    return swing;
}

double rodAngle(const World& world) {
    const Vector3 arm = world.bodies()[1].position - kPivot;
    return std::atan2(double(arm.x), -double(arm.y));
}

// Брусок отпущен с размахом amplitude: период по формуле, потеря и рост энергии, расхождение шарнира.
void checkRodSwing(double amplitude, const char* name) {
    const World start = singlePendulum(amplitude);
    const double swingEnergy = mechanicalEnergy(start) - mechanicalEnergy(singlePendulum(0));
    const Swing swing = swingFor(start, swingEnergy, rodAngle);
    const double expected = formulaPeriod(amplitude);
    std::printf("  %s: период %.5f с при формуле %.5f (%+.3f %%); за 100 с потеря %.3f %% энергии размаха, рост средней до %.3f %%, колебание до %.3f %%, расхождение %.3f мм\n",
                name, swing.period, expected, 100 * (swing.period / expected - 1), 100 * swing.loss, 100 * swing.rise, 100 * swing.ripple, 1e3 * swing.gap);
    CHECK(std::fabs(swing.period / expected - 1) < kPeriodTolerance, "%s: период %.5f с вместо %.5f (%+.3f %%)", name, swing.period, expected,
          100 * (swing.period / expected - 1));
    CHECK(swing.loss < kLossLimit, "%s: за 100 с потеряно %.3f %% энергии размаха", name, 100 * swing.loss);
    CHECK(swing.rise < kRiseLimit, "%s: энергия в среднем выросла на %.3f %% размаха", name, 100 * swing.rise);
    CHECK(swing.ripple < kRippleLimit, "%s: энергия в один кадр выросла на %.3f %% размаха", name, 100 * swing.ripple);
    CHECK(swing.gap < kGapLimit, "%s: шарнир разошёлся на %.3f мм", name, 1e3 * swing.gap);
}

void smallSwingKeepsPeriodAndEnergy() { checkRodSwing(0.1, "малый размах 0,1 рад"); }

void largeSwingKeepsPeriodAndEnergy() { checkRodSwing(2 * kPiExact / 3, "большой размах 120°"); }

// Двойной маятник, отпущенный с углами first и second от вертикали, за 100 с.
Swing doubleSwing(double first, double second) {
    const World start = doublePendulum(first, second);
    const double swingEnergy = mechanicalEnergy(start) - mechanicalEnergy(doublePendulum(0, 0));
    const Swing swing = swingFor(start, swingEnergy, [](const World& world) { return rodAngle(world); });
    std::printf("  двойной маятник (%.2f, %.2f рад): за 100 с потеря %.3f %% энергии размаха, рост средней до %.3f %%, колебание до %.3f %%, расхождение %.3f мм\n",
                first, second, 100 * swing.loss, 100 * swing.rise, 100 * swing.ripple, 1e3 * swing.gap);
    return swing;
}

// Небольшой размах двойного маятника не хаотичен, и энергию он хранит так же, как одиночный.
void regularDoublePendulumKeepsEnergy() {
    const Swing swing = doubleSwing(1.5, 1.0);
    CHECK(swing.loss < kLossLimit, "двойной маятник: за 100 с потеряно %.3f %% энергии размаха", 100 * swing.loss);
    CHECK(swing.rise < kRiseLimit, "двойной маятник: энергия в среднем выросла на %.3f %% размаха", 100 * swing.rise);
    CHECK(swing.gap < kGapLimit, "двойной маятник: шарниры разошлись на %.3f мм", 1e3 * swing.gap);
}

// Бурный двойной маятник (120° и 60°): звенья крутятся быстро, и сочленения надо решать вместе (Linkage).
void burstDoublePendulumKeepsEnergy() {
    const Swing swing = doubleSwing(2 * kPiExact / 3, kPiExact / 3);
    CHECK(swing.loss < kLossLimit, "бурный двойной маятник: потеря %.3f %% размаха", 100 * swing.loss);
    CHECK(swing.rise < kRiseLimit, "бурный двойной маятник: рост %.3f %% размаха", 100 * swing.rise);
    CHECK(swing.gap < kGapLimit, "бурный двойной маятник: шарниры разошлись на %.3f мм", 1e3 * swing.gap);
}

// Груз тяжелее звена в ratio раз на цепи из десяти звеньев, отпущенной под углом angle от вертикали.
World loadedChain(double ratio, double angle) {
    constexpr double kLength = 0.2, kThickness = 0.02, kDensity = 1000;
    World world = makeWorld();
    const Vector3 along{Real(std::sin(angle)), Real(-std::cos(angle)), 0};
    const double half = (angle - kPiExact / 2) / 2; // звено вдоль своей оси x
    const Quaternion turn{Real(std::cos(half)), 0, 0, Real(std::sin(half))};
    BodyId last = world.addBody(Body{});
    const auto hang = [&](int place, Vector3 halfExtents, double density) {
        const Vector3 joint = kPivot + Real(kLength * place) * along;
        Body body = Body::box(halfExtents, Real(density), joint + Real(kLength / 2) * along);
        body.orientation = turn;
        body.filter.group = 1; // соседние звенья не касаются
        const BodyId next = world.addBody(body);
        addBallJoint(world, last, next, joint);
        last = next;
    };
    for (int k = 0; k < 10; ++k) hang(k, {Real(kLength / 2), Real(kThickness), Real(kThickness)}, kDensity);
    const double loadDensity = kDensity * ratio * kThickness * kThickness / (kLength * kLength / 4);
    hang(10, {Real(kLength / 2), Real(kLength / 2), Real(kLength / 2)}, loadDensity);
    return world;
}

// Плавное качание под 45° держит энергию. Рывок — цепь отпущена горизонтально, провисает и натягивается — вправе её
// терять, но не прибавлять. Без LinkageStretch цепь взрывалась и там, и там.
void loadedChainHolds(double ratio, double angle, double lossLimit, double gapLimit) {
    constexpr double kRise = 0.03;
    World world = loadedChain(ratio, angle);
    const Body& load = world.bodies().back();
    const double scale = kGravity * 2 / double(load.mass.inverseMass); // вес груза на длине цепи
    const double start = mechanicalEnergy(world);
    double lowest = 0, highest = 0, gap = 0;
    for (int frame = 0; frame < 600; ++frame) {
        world.step(kFrame);
        const double change = (mechanicalEnergy(world) - start) / scale;
        lowest = std::min(lowest, change);
        highest = std::max(highest, change);
        gap = std::max(gap, double(world.joints().largestError(world.bodies())));
    }
    std::printf("  груз %.0f : 1 на цепи, %.0f°: потеря до %.3f %%, прибавка до %.3f %%, расхождение %.4f мм\n", ratio,
                angle * 180 / kPiExact, -100 * lowest, 100 * highest, 1e3 * gap);
    CHECK(-lowest < lossLimit, "груз %.0f : 1 на цепи: потеря %.3f %%", ratio, -100 * lowest);
    CHECK(highest < kRise, "груз %.0f : 1 на цепи: прибавка %.3f %%", ratio, 100 * highest);
    CHECK(gap < gapLimit, "груз %.0f : 1 на цепи: сочленения разошлись на %.4f мм", ratio, 1e3 * gap);
}

// Насколько глубоко вошли друг в друга звенья, м.
double deepestOverlap(const World& world) {
    double deepest = 0;
    for (const ContactPair& pair : PairFinder(world.bodies(), world.gravity).pairs(0, world.joints()))
        if (pair.inContact())
            deepest = std::max(deepest, double(overlapDepth(world.bodies()[size_t(pair.a)], world.bodies()[size_t(pair.b)])));
    return deepest;
}

// Та же цепь с лёгким грузом, но звенья сталкиваются: касания и сочленения решаются вместе. Удары вправе отнимать энергию,
// прибавлять — нет, сочленения держатся, а звенья не входят друг в друга, как бы быстро за кадр ни развернулись.
void collidingChainHolds() {
    constexpr double kRise = 0.01, kGapLimit = 5e-3, kOverlapLimit = 1e-3;
    World world = loadedChain(1, kPiExact / 2);
    for (size_t i = 0; i < world.bodies().size(); ++i) world.body(BodyId(int(i))).filter.group = 0;
    double scale = 0; // энергия падения всей цепи до вертикали: звенья тут не легче груза
    for (size_t i = 1; i < world.bodies().size(); ++i)
        scale += kGravity * 0.2 * (double(i) - 0.5) / double(world.bodies()[i].mass.inverseMass);
    const double start = mechanicalEnergy(world);
    double highest = 0, gap = 0, overlap = 0;
    for (int frame = 0; frame < 900; ++frame) {
        world.step(kFrame);
        highest = std::max(highest, (mechanicalEnergy(world) - start) / scale);
        gap = std::max(gap, double(world.joints().largestError(world.bodies())));
        overlap = std::max(overlap, deepestOverlap(world));
    }
    std::printf("  цепь, звенья сталкиваются: прибавка до %.3f %%, расхождение %.3f мм, вход %.3f мм\n", 100 * highest,
                1e3 * gap, 1e3 * overlap);
    CHECK(overlap < kOverlapLimit, "звенья сталкиваются: вошли друг в друга на %.3f мм", 1e3 * overlap);
    CHECK(highest < kRise, "звенья сталкиваются: прибавка %.3f %%", 100 * highest);
    CHECK(gap < kGapLimit, "звенья сталкиваются: сочленения разошлись на %.3f мм", 1e3 * gap);
}

// Цепь висит вертикально и стоит. Мягкие связи под весом за первую секунду проседают и чуть отскакивают (это упругость связей,
// а не приток энергии); после этого расти энергии не из чего: за 100 с — не больше kChainRiseLimit над достигнутым наименьшим.
void hangingChainGainsNoEnergy() {
    constexpr int settleFrames = 60;
    World world = hangingChain();
    const double start = mechanicalEnergy(world);
    double rebound = 0, drift = 0, lowest = 0, gap = 0;
    for (int frame = 1; frame <= kFrames; ++frame) {
        world.step(kFrame);
        const double change = mechanicalEnergy(world) - start;
        double& rise = frame <= settleFrames ? rebound : drift;
        if (frame == settleFrames + 1) lowest = change;
        rise = std::max(rise, change - lowest);
        lowest = std::min(lowest, change);
        gap = std::max(gap, double(world.joints().largestError(world.bodies())));
    }
    std::printf("  цепь в покое: мягкие связи провисли на %.3f мДж, в первую секунду энергия отскочила на %.3f мДж, дальше за 100 с выросла не более чем на %.4f мДж, расхождение %.3f мм\n",
                -1e3 * lowest, 1e3 * rebound, 1e3 * drift, 1e3 * gap);
    CHECK(drift < kChainRiseLimit, "цепь в покое после первой секунды набрала %.4f мДж сверх достигнутого наименьшего", 1e3 * drift);
    CHECK(rebound < kChainReboundLimit, "цепь в покое в первую секунду отскочила на %.3f мДж", 1e3 * rebound);
}

// Без тяжести брусок на оси вращается вечно: энергия постоянна. Потеря допустима до kLossLimit, рост — только до kSpinGrowthLimit:
// энергия из ничего хуже потери.
void checkSpin(World world, const char* name) {
    const double start = mechanicalEnergy(world);
    double gap = 0;
    for (int frame = 0; frame < kFrames; ++frame) {
        world.step(kFrame);
        gap = std::max(gap, double(world.joints().largestError(world.bodies())));
    }
    const double change = (mechanicalEnergy(world) - start) / start;
    std::printf("  %s: за 100 с энергия %+.4f %%, расхождение %.3f мм\n", name, 100 * change, 1e3 * gap);
    CHECK(-change < kLossLimit, "%s: за 100 с потеряно %.4f %% энергии", name, -100 * change);
    CHECK(change < kSpinGrowthLimit, "%s: за 100 с набрано %.4f %% энергии из ничего", name, 100 * change);
    CHECK(gap < kGapLimit, "%s: шарнир разошёлся на %.3f мм", name, 1e3 * gap);
}

// Тонкий брусок маятника, раскрученный до скорости, какую у него внизу даёт размах 120°.
void spinWithoutGravityKeepsEnergy() {
    constexpr double omega = 7.4;
    World world = singlePendulum(kPiExact / 2);
    world.gravity = {};
    Body& rod = world.body(BodyId(1));
    const Vector3 inertia{1 / rod.mass.inverseInertia.x, 1 / rod.mass.inverseInertia.y, 1 / rod.mass.inverseInertia.z};
    rod.angularMomentum = rod.orientation.rotate(inertia.scaled(rod.orientation.rotateInverse({0, 0, Real(omega)})));
    rod.linearMomentum = Real(mass(rod)) * Vector3{0, 0, Real(omega)}.cross(rod.position - kPivot);
    checkSpin(world, "вращение без тяжести 7,4 рад/с");
}

// Брусок 0,8 × 0,1 × 0,1 м, ось на конце, скорость от 5 до 40 рад/с: поворот за подшаг — от 0,6° до 4,8°.
World spinner(double omega) {
    World world = makeWorld();
    world.gravity = {};
    const BodyId base = world.addBody(Body{});
    Body rod = Body::box({0.4, 0.05, 0.05}, 1000, {0.4, 0, 0});
    rod.linearMomentum = {0, Real(mass(rod) * omega * 0.4), 0};
    rod.angularMomentum = {0, 0, Real(omega) / rod.mass.inverseInertia.z};
    addHinge(world, base, world.addBody(rod), {0, 0, 0}, {0, 0, 1});
    return world;
}

void fastSpinnerKeepsEnergy() {
    for (const double omega : {5.0, 10.0, 20.0, 40.0}) {
        char name[64];
        std::snprintf(name, sizeof name, "вертушка %.0f рад/с", omega);
        checkSpin(spinner(omega), name);
    }
}

// Два бруска на одном сочленении летят без сил, крутятся навстречу и кувыркаются: tilt — общая поперечная скорость,
// рад/с. Энергия и момент импульса обязаны сохраниться, как у одного твёрдого тела.
World tumblingPair(double spinA, double spinB, double tilt, bool isHinge) {
    World world;
    world.method = StepMethod::Realtime;
    world.gravity = {0, 0, 0};
    const Vector3 common{Real(tilt), Real(0.7 * tilt), 0};
    BodyId ids[2];
    const double lengths[2] = {0.33, 0.42}, spins[2] = {spinA, spinB};
    for (int i = 0; i < 2; ++i) {
        const Vector3 center{Real(i == 0 ? -lengths[i] : lengths[i]), 0, 0};
        Body rod = Body::box({Real(lengths[i]), Real(0.05), Real(0.09)}, 1000, center);
        const Vector3 spin = common + Vector3{0, 0, Real(spins[i])};
        rod.linearMomentum = Real(mass(rod)) * spin.cross(center);
        const Vector3 inverse = rod.mass.inverseInertia;
        rod.angularMomentum = {spin.x / inverse.x, spin.y / inverse.y, spin.z / inverse.z};
        rod.filter.group = 1;
        ids[i] = world.addBody(rod);
    }
    if (isHinge)
        addHinge(world, ids[0], ids[1], {0, 0, 0}, {0, 0, 1});
    else
        addBallJoint(world, ids[0], ids[1], {0, 0, 0});
    return world;
}

void tumblingPairKeepsEnergy() {
    for (const bool isHinge : {true, false})
        for (const double spin : {3.0, 10.0}) {
            char name[96];
            std::snprintf(name, sizeof name, "пара на %s, %.0f рад/с", isHinge ? "шарнире" : "шаре", spin);
            checkSpin(tumblingPair(spin, -0.9 * spin, 0.05 * spin, isHinge), name);
        }
}

} // namespace

void pendulumTests() {
    tumblingPairKeepsEnergy();
    spinWithoutGravityKeepsEnergy();
    fastSpinnerKeepsEnergy();
    smallSwingKeepsPeriodAndEnergy();
    largeSwingKeepsPeriodAndEnergy();
    regularDoublePendulumKeepsEnergy();
    burstDoublePendulumKeepsEnergy();
    for (const double ratio : {100.0, 1000.0, 10000.0}) {
        loadedChainHolds(ratio, kPiExact / 4, 0.01, 1e-5);
        loadedChainHolds(ratio, kPiExact / 2, 0.5, 1e-3);
    }
    hangingChainGainsNoEnergy();
    collidingChainHolds();
}
