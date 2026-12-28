// Сочленения запирают ровно то, что должны, и не расходятся: шарнир, ползун, сварка, кардан, цепи.
#include "Check.hpp"
#include "TestWorld.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

namespace {
using namespace kp;
using namespace kp::test;

// Маятник: шар на невесомом плече в метр, шаровое сочленение с неподвижной точкой, размах 0,5 рад.
// Период с конечным размахом — T = 2π √(I / m g l) / AGM(1, cos(θ/2)). Схема шага симметрична во
// времени (SHAKE + RATTLE, ExactStep::computeForces), поэтому ошибка периода — второго порядка, а
// энергия колеблется, но не растёт.
void pendulumKeepsPeriodAndEnergy() {
    double periodError[2] = {}, energyError[2] = {};
    for (int run = 0; run < 2; ++run) {
        const int rate = run == 0 ? 60 : 120;
        World world;
        const BodyId pivot = world.addBody(Body::sphere(0.01, 0));
        const BodyId bob = world.addBody(Body::sphere(0.05, 1000, {Real(std::sin(0.5)), Real(-std::cos(0.5)), 0}));
        addBallJoint(world, pivot, bob, {});
        const double start = energyOf(world);
        double last = double(world.bodies()[1].position.x), first = -1, latest = -1, armError = 0;
        int crossings = 0;
        for (int step = 0; step < 10 * rate; ++step) {
            world.step(Real(1) / rate);
            const Body& b = world.bodies()[1];
            energyError[run] = std::fmax(energyError[run], std::fabs(energyOf(world) - start) / std::fabs(start));
            armError = std::fmax(armError, std::fabs(double(b.position.length()) - 1));
            const double x = double(b.position.x);
            if (last > 0 && x <= 0) {
                latest = (step + last / (last - x)) / rate;
                if (first < 0) first = latest;
                ++crossings;
            }
            last = x;
        }
        double a = 1, g = std::cos(0.25);
        for (int i = 0; i < 20; ++i) {
            const double mean = (a + g) / 2;
            g = std::sqrt(a * g), a = mean;
        }
        const double exact = 2 * 3.141592653589793 / a * std::sqrt((1 + 0.4 * 0.05 * 0.05) / 9.81);
        periodError[run] = std::fabs((latest - first) / (crossings - 1) / exact - 1);
        CHECK(armError < 1e-9, "плечо маятника изменилось на %.2e м при шаге 1/%d", armError, rate);
    }
    std::printf("  маятник: ошибка периода %.2e при шаге 1/60 и %.2e при 1/120 (в %.2f раза меньше); энергия "
                "колеблется в пределах %.2e и %.2e\n",
                periodError[0], periodError[1], periodError[0] / periodError[1], energyError[0], energyError[1]);
    CHECK(periodError[0] < 3e-4 && energyError[0] < 3e-4, "маятник при шаге 1/60: ошибка периода %.2e, энергии %.2e",
          periodError[0], energyError[0]);
    CHECK(periodError[0] / periodError[1] > 3 && periodError[0] / periodError[1] < 5,
          "ошибка периода не второго порядка: при вдвое меньшем шаге в %.2f раза меньше",
          periodError[0] / periodError[1]);
}

// Один буфер проходит через подвижное и неподвижное сочленения, затем используется ещё раз.
void jointRowsReuseStorage() {
    World world;
    const auto base = world.addBody(Body{});
    const auto body = world.addBody(Body::box({1, 1, 1}, 1));
    const auto& slider = addSlider(world, base, body, {}, {1, 0, 0});
    std::vector<Bond> rows(9);
    const auto capacity = rows.capacity();
    slider.writeBonds(world.bodies(), world.bodies(), rows);
    CHECK(rows.size() == 5, "slider replaces old rows");
    auto fixed = world.bodies();
    fixed[static_cast<std::size_t>(body)] = Body{};
    slider.writeBonds(fixed, fixed, rows);
    CHECK(rows.empty(), "two static bodies leave no rows");
    slider.writeBonds(world.bodies(), world.bodies(), rows);
    CHECK(rows.size() == 5 && rows.capacity() == capacity, "reuse the same capacity");
}

// Брусок на шарнире качается вокруг оси, а ось и точка крепления стоят.
void hingeOnlyTurns() {
    World world;
    const BodyId base = world.addBody(anchor());
    const BodyId bar = world.addBody(Body::box({0.5, 0.05, 0.03}, 1000, {0.5, 0, 0}));
    addHinge(world, base, bar, {}, {0, 0, 1});
    double axisError = 0, anchorError = 0, lowest = 0;
    for (int step = 0; step < 300; ++step) {
        world.step(kFrame);
        const Body& b = world.bodies()[1];
        lowest = std::fmin(lowest, double(b.position.y));
        axisError = std::fmax(axisError, 1 - std::fabs(double(b.pose().direction({0, 0, 1}).z)));
        anchorError = std::fmax(anchorError, double(b.pose().point({-0.5, 0, 0}).length()));
    }
    CHECK(axisError < 1e-12 && anchorError < 1e-9, "шарнир: ось ушла на %.2e, точка — на %.2e м", axisError,
          anchorError);
    CHECK(lowest < -0.45, "шарнир не дал телу качаться: центр опустился только до %.3f м", lowest);
}

// Ползун по оси под 30° к вертикали: ускорение g cos 30°, путь за секунду — половина его.
void sliderOnlySlides() {
    World world;
    const BodyId base = world.addBody(anchor());
    const BodyId block = world.addBody(Body::box({0.1, 0.07, 0.05}, 1000));
    const Vector3 axis{Real(0.5), Real(-0.86602540378443865), 0};
    addSlider(world, base, block, {}, axis);
    run(world, 60);
    const Body& b = world.bodies()[1];
    const double along = double(b.position.dot(axis));
    CHECK_NEAR(along, 0.5 * 9.81 * 0.86602540378443865, 1e-9);
    CHECK(double((b.position - Real(along) * axis).length()) < 1e-9, "ползун ушёл с оси на %.2e м",
          double((b.position - Real(along) * axis).length()));
    CHECK(1 - std::fabs(double(b.orientation.w)) < 1e-12, "ползун повернулся: w = %.15f", double(b.orientation.w));
}

// Консоль: брусок приварен к неподвижному телу боком.
void weldHoldsCantilever() {
    World world;
    const BodyId base = world.addBody(anchor());
    const BodyId beam = world.addBody(Body::box({0.5, 0.05, 0.03}, 1000, {0.55, 0, 0}));
    addWeld(world, base, beam, {0.05, 0, 0});
    run(world, 120);
    const Body& b = world.bodies()[1];
    CHECK(double((b.position - Vector3{0.55, 0, 0}).length()) < 1e-9 && double(b.linearVelocity().length()) < 1e-9,
          "приваренный брусок сдвинулся на %.2e м, скорость %.2e м/с",
          double((b.position - Vector3{0.55, 0, 0}).length()), double(b.linearVelocity().length()));
}

// Крестовине нужны две разные оси. Параллельные давали бы деление на ноль и «не число» в позе тела.
void cardanRefusesParallelAxes() {
    const auto isRefused = [](Vector3 axis, Vector3 cross) {
        World world;
        const BodyId base = world.addBody(Body::box({0.1, 0.1, 0.1}, 0));
        const BodyId rod = world.addBody(Body::box({0.1, 0.5, 0.1}, 1000, {0, -0.6, 0}));
        try {
            addCardan(world, base, rod, {}, axis, cross);
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    CHECK(isRefused({0, 1, 0}, {0, 2, 0}), "кардан принял: параллельные оси");
    CHECK(isRefused({0, 1, 0}, {0, -1, 0}), "кардан принял: встречные оси");
    CHECK(isRefused({1, 2, 3}, {0.1, 0.2, 0.3}), "кардан принял: оси параллельны с точностью до округления");
    CHECK(isRefused({0, 0, 0}, {1, 0, 0}), "кардан принял: нулевой вал");
    CHECK(isRefused({1, 0, 0}, {0, 0, 0}), "кардан принял: нулевая крестовина");
    CHECK(!isRefused({0, 1, 0}, {1, 0, 0}), "кардан отказал перпендикулярным осям");
    CHECK(!isRefused({0, 1, 0}, {0.001, 1, 0}), "кардан отказал осям под углом 0,001 рад");
}

// Карданное сочленение: вал b на крестовине неподвижного тела a. Свободны два поворота —
// вал качается и вниз, и вбок, — а кручение вокруг его оси заперто: ось z вала остаётся
// перпендикулярной оси y крестовины.
void cardanSwingsBothWays() {
    World world;
    const BodyId base = world.addBody(anchor());
    Body shaft = Body::box({0.3, 0.03, 0.05}, 1000, {0.3, 0, 0});
    shaft.linearMomentum = {0, 0, Real(0.4) / shaft.mass.inverseMass};     // толчок вбок
    shaft.angularMomentum = {Real(2) / shaft.mass.inverseInertia.x, 0, 0}; // и попытка закрутить вал
    const BodyId id = world.addBody(shaft);
    addCardan(world, base, id, {}, {1, 0, 0}, {0, 1, 0});
    double crossError = 0, anchorError = 0, lowest = 0, sideways = 0;
    for (int step = 0; step < 240; ++step) {
        world.step(kFrame);
        const Body& b = world.bodies()[1];
        crossError = std::fmax(crossError, std::fabs(double(b.pose().direction({0, 0, 1}).y)));
        anchorError = std::fmax(anchorError, double(b.pose().point({-0.3, 0, 0}).length()));
        lowest = std::fmin(lowest, double(b.position.y)),
        sideways = std::fmax(sideways, std::fabs(double(b.position.z)));
    }
    CHECK(anchorError < 1e-9 && crossError < 1e-9, "кардан: точка ушла на %.2e м, оси крестовины разошлись на %.2e",
          anchorError, crossError);
    CHECK(lowest < -0.2 && sideways > 0.02, "кардан не дал валу качаться в двух плоскостях: вниз %.3f м, вбок %.3f м",
          lowest, sideways);
}

// Цепь из двадцати шаров на шаровых сочленениях: висит неподвижно; отпущенная горизонтально —
// качается, и ни одно сочленение не расходится.
void chainsHold() {
    for (bool swinging : {false, true}) {
        World world;
        const Vector3 along = swinging ? Vector3{1, 0, 0} : Vector3{0, -1, 0};
        BodyId previous = world.addBody(Body::sphere(0.02, 0));
        const int links = swinging ? 3 : 20;
        for (int k = 1; k <= links; ++k) {
            const BodyId bead = world.addBody(Body::sphere(0.02, 1000, Real(0.1 * k) * along));
            addBallJoint(world, previous, bead, Real(0.1 * (k - 0.5)) * along);
            previous = bead;
        }
        double gap = 0, speed = 0;
        for (int step = 0; step < 60; ++step) {
            world.step(kFrame);
            gap = std::fmax(gap, jointGap(world));
        }
        for (const Body& body : world.bodies()) speed = std::fmax(speed, double(body.linearVelocity().length()));
        CHECK(gap < 1e-9, "%s цепь: сочленение разошлось на %.2e м", swinging ? "качающаяся" : "висящая", gap);
        if (!swinging) CHECK(speed < 1e-9, "висящая цепь движется со скоростью %.2e м/с", speed);
    }
}

// Шаг как Box3D держит сочленения: маятник из шара на нити и цепь из пяти звеньев на шарнирах при настройках окна (кадр
// 1/60 с, 8 подшагов, сочленения 120 Гц). Связи строились раз за кадр по позам его начала, и все подшаги правили одну и
// ту же ошибку положения: разрыв маятника 230 мм, цепи — метры (окно, 2026-12-13). Допуск 5 мм — с запасом над
// мягкостью пружины 120 Гц.
void realtimeStepJointsHold() {
    World world = worldOf(StepMethod::Realtime);
    world.settings.substeps = 8, world.settings.jointHertz = 120;
    const BodyId pivot = world.addBody(anchor({0, 2, 0}));
    addBallJoint(world, pivot, world.addBody(Body::sphere(0.1, 1000, {1, 2, 0})), {0, 2, 0});
    BodyId last = pivot;
    for (int k = 0; k < 5; ++k) {
        const BodyId link = world.addBody(Body::box({0.1, 0.02, 0.02}, 1000, {Real(-0.1 - 0.2 * k), 2, 0}));
        addHinge(world, last, link, {Real(-0.2 * k), 2, 0}, {0, 0, 1});
        last = link;
    }
    double worst = 0;
    for (int frame = 0; frame < 120; ++frame) {
        world.step(kFrame);
        worst = std::fmax(worst, jointGap(world));
    }
    CHECK(worst < 5e-3, "шаг как Box3D: разрыв сочленений за 2 с — %.1f мм", 1e3 * worst);
}

// Приваренный брусок провисает под своим весом на долю миллиметра, а два шарнирных бруска, падая из горизонтали,
// не расходятся больше чем на 6 мм: связь мягкая и под нагрузкой F расходится на F / (m ω²).
void softJointsStayTogether() {
    for (int kind = 0; kind < 2; ++kind) {
        World world = worldOf(StepMethod::Realtime);
        BodyId previous = world.addBody(anchor({0, 3, 0}));
        for (int i = 0; i <= kind; ++i) {
            const BodyId link = world.addBody(Body::box({0.1, 0.03, 0.03}, 1000, {0.1 + 0.2 * i, 3, 0}));
            if (kind == 0) addWeld(world, previous, link, {0.2 * i, 3, 0});
            else addHinge(world, previous, link, {0.2 * i, 3, 0}, {0, 0, 1});
            previous = link;
        }
        Real worst = 0;
        for (int frame = 0; frame < 300; ++frame)
            world.step(kFrame), worst = std::max(worst, world.joints().largestError(world.bodies()));
        CHECK(worst < (kind == 0 ? 6e-4 : 6e-3), "сочленение в шаге с постоянной ценой расходится");
    }
}

// Два бруска на шаровом сочленении падают на пол с высоты 0,7 м и ударяются о него на 3,7 м/с. Брусок, который быстрее
// своей толщины за кадр, касание с неподвижной опорой раньше получал только от проверки пути: конец кадра
// останавливал его одного, второй шёл дальше, и сочленение рвалось.
// Допуск 5 мм — как у шага с постоянной ценой в остальных проверках сочленений.
void fastJointedBarsHitFloor() {
    World world = worldOf(StepMethod::Realtime);
    world.addBody(slab(100));
    const Vector3 firstHalf{0.1103, 0.1743, 0.0871};
    const Vector3 secondHalf{0.1810, 0.1583, 0.1656};
    const Vector3 first{0, 0.8753, 0};
    const Vector3 anchorPoint = first + Vector3{firstHalf.x + Real(0.01), 0, 0};
    const Vector3 second = anchorPoint + Vector3{secondHalf.x + Real(0.01), 0, 0};
    const BodyId a = world.addBody(Body::box(firstHalf, 1000, first));
    const BodyId b = world.addBody(Body::box(secondHalf, 1000, second));
    addBallJoint(world, a, b, anchorPoint);
    Real worst = 0;
    for (int frame = 0; frame < 60; ++frame)
        world.step(kFrame), worst = std::max(worst, world.joints().largestError(world.bodies()));
    CHECK(worst < 5e-3, "быстрые бруски на сочленении у пола: разрыв %.1f мм", 1e3 * double(worst));
}

} // namespace

void jointTests() {
    pendulumKeepsPeriodAndEnergy();
    jointRowsReuseStorage();
    hingeOnlyTurns();
    sliderOnlySlides();
    weldHoldsCantilever();
    cardanSwingsBothWays();
    cardanRefusesParallelAxes();
    chainsHold();
    realtimeStepJointsHold();
    softJointsStayTogether();
    fastJointedBarsHitFloor();
}
