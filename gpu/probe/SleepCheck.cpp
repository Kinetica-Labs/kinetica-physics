// gpu-sleep — сон островов массового режима (CubeSleep) против точных ответов, на том устройстве, что выбрано запуском (карта
// или KP_DEVICE=cpu). Куб с ребром 0,2 м, масса 8 кг; кадр 1/60 с, 4 подшага; порог сна 0,05 м/с, время покоя 0,5 с — как у
// Box3D; покой тела — по уходу от опорной позы, как у Jolt (SleepKernels.cu). Близнец — та же сцена без сна (sleepSpeed = 0, как по умолчанию); сцена и близнец идут по очереди: на карте у каждой
// системы свой контекст, две разом не работают. Допуски записаны до прогона:
//   засыпание: куб, упавший с 0,3 м, на кадре 20 ещё не спит, к кадру 120 спит; скорость и вращение спящего — точно нули; за
//     следующие 300 кадров его поза не меняется ни на бит; высота — как у близнеца, 0,1 мм; близнец не спит никогда;
//   будит импульс: 8 Н·с вверх спящему кубу — на следующем кадре он не спит; через 0,1 с высота 0,1 + v t − g t (t + h) / 2 =
//     0,1489 м — 3 мм и как у близнеца с тем же импульсом — 0,1 мм (сон ответа не меняет);
//   будит сила: 2 m g вверх шесть кадров — v = g t = 0,981 м/с — 1 %;
//   будит перенос: из спящей стопки двух кубов нижний перенесён на метр вбок или на 20 м вверх (там у него пар нет) — верхний на следующем кадре не спит и через
//     секунду лежит на полу: высота 0,1 м — 3 мм; куб-свидетель в трёх метрах (свой остров) всё это время спит, его поза не
//     меняется ни на бит;
//   будит касание: на спящую стопку из трёх кубов падает четвёртый (висел на силе m g в 0,5 м над стопкой, отпущен): через 23
//     кадра (касание — на 19-м) не спит ни один; через 3 с спят все четыре, высоты — как у близнеца, 1 мм;
//   будит ведомая площадка: куб спит на стоящей площадке; площадка пошла вверх 0,2 м/с — через секунду куб не спит, стоит на
//     ней (2 мм) и идёт с ней (2 мм/с);
//   медленная ведомая площадка: идёт вверх 0,02 м/с — медленнее порога сна — с кубом на ней; через 3 с не спят ни она, ни куб,
//     площадка прошла v t = 0,06 м — 10⁻⁴ м, куб стоит на ней — 2 мм (уснув, площадка встала бы);
//   будит опущенный пол: пол под спящим кубом перенесён на 0,5 м вниз — через 1,5 с куб лежит на новом месте, 3 мм;
//   куча: 100 кубов (5 × 5 в слое, 4 слоя, 5 мм между соседями) через 4 с спят все; импульс 4 Н·с вверх верхнему угловому — на
//     следующем кадре не спит ни он, ни три куба под ним; ещё через 4 с снова спят все, места кубов — как у близнеца, 2 мм;
//   ровный ход и поворот на месте: куб без трения с центром в начале координат. Идёт 0,1 м/с — быстрее порога: через 3 с не
//     спит, путь v t = 0,3 м — 1 мм. Вращается на месте 1 рад/с (угол куба идёт 0,17 м/с): не спит, cos половины угла 3 рад —
//     0,0707 — 0,002. Идёт 0,03 м/с — медленнее порога: засыпает и встаёт (цена правила), путь v (T + 1…2 кадра) — 0,0155 м — 1 мм;
//   пары сверх 64 цветов: две плиты на полу, на каждой сотня кубов (у плиты 101 пара с точками — остаток решается парами
//     переполнения); через 4 с спят все 202 тела; импульс 8 Н·с кубу левой плиты — 30 кадров, пока левый остров не спит,
//     правый спит: скорости его тел — точно нули, позы не меняются ни на бит;
//   сложные тела затихают: двенадцать тел из кусков — табурет, ёж, уголок, тор, по три разных поворота, — падают порознь с
//     0,4 м; через 6 с спят все (в куче из 10 000 таких тел один уголок вращался на полу около 1 рад/с, не затухая);
//   сон по телам (wakeDepth = 2 — будят два слоя касания вокруг движущегося тела): столб из шести спящих кубов, импульс 4 Н·с
//     вверх верхнему — на следующем кадре не спят три верхних, три нижних спят; через 4 с спят все, высоты — как при пробуждении
//     острова целиком (wakeDepth = 0), 3 мм (спящие нижние кубы не доседают: осадка столба — 2,8 мм), и ни один куб не висит и
//     не вдавлен: зазор между соседями 197…200,5 мм;
//     нижний куб такого столба унесён на 3 м вбок — через 2 с остальные лежат столбом на полу, высоты — как у близнеца, 3 мм;
//     на спящую кучу из ста кубов с 5 см падает куб — через 4 с спят все, места — как у близнеца, 5 мм;
//     ряд из восьми кубов без трения, первому — 1 м/с вдоль ряда: импульс сохраняется, средняя скорость ряда 0,125 м/с — 2 %,
//     когда остров будят целиком; при двух слоях — известная дыра приближения: спящий куб стоит как неподвижный, и ряд от
//     него отскакивает (печатается; закроет пробуждение спящего по давлению соседа, docs/ROADMAP.md, Д3);
//   тело с сочленением не спит: два куба на полу, связанные шаровым сочленением, через 3 с не спят; свободный куб рядом спит;
//   отказ со словами: сон без островов (islandPairs = 0).
// Код выхода — число отказов.

#include "CubeScenes.h"
#include "Rig.h"

#include <joints/BallAndSocketJoint.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <tuple>

using namespace kp;
using kp::gpu::CubeBodies;
using kp::gpu::CubeSystem;

namespace {

// Сцена со сном (порог и время Box3D) или её близнец без сна; depth — сколько слоёв касания будит движущееся тело (0 — остров).
Rig rigOf(bool sleeping, int depth = 0) {
    Rig rig(true);
    rig.settings.sleepSpeed = sleeping ? 0.05f : 0, rig.settings.wakeDepth = depth;
    return rig;
}

bool asleep(const Rig& rig, int body) { return rig.state(body).asleep; }
int sleepers(const Rig& rig) {
    const std::vector<CubeSystem::State>& states = rig.cubes->bodies().states();
    return int(std::count_if(states.begin(), states.end(), [](const CubeSystem::State& s) { return s.asleep; }));
}
// Числа близнеца без сна: play ставит сцену, ведёт её и отдаёт числа.
template <class Play> auto twinOf(Play&& play) {
    Rig twin = rigOf(false);
    return play(twin);
}
// Поза тела числами как есть — для сверки «ни на бит».
std::array<float, 7> poseOf(const Rig& rig, int body) {
    std::array<float, 7> pose;
    std::copy_n(rig.state(body).position, 3, pose.begin()), std::copy_n(rig.state(body).orientation, 4, pose.begin() + 3);
    return pose;
}

void fallsAsleep() {
    std::printf("засыпание\n");
    // Спит ли куб на кадре 20 и где он на кадре 120.
    const auto land = [](Rig& r) {
        r.floor(), r.cube({0, 0.4, 0}), r.start(), r.run(20);
        const bool early = asleep(r, 1);
        return r.run(100), std::tuple{early, double(r.position(1).y)};
    };
    const double twinHeight = std::get<1>(twinOf([&](Rig& twin) {
        const auto landed = land(twin);
        twin.run(300);
        CHECK(!asleep(twin, 1), "куб спит при sleepSpeed = 0");
        return landed;
    }));
    Rig rig = rigOf(true);
    CHECK(!std::get<0>(land(rig)), "куб спит, не успев лечь");
    CHECK(asleep(rig, 1), "куб не уснул за 2 с");
    CHECK(rig.velocity(1).length() == 0 && rig.spin(1).length() == 0, "у спящего куба скорость не ноль");
    expect("высота уснувшего куба против близнеца без сна, м", rig.position(1).y, twinHeight, 1e-4);
    const std::array<float, 7> pose = poseOf(rig, 1);
    rig.run(300);
    CHECK(asleep(rig, 1) && poseOf(rig, 1) == pose, "поза спящего куба изменилась");
}

void impulseWakes() {
    std::printf("будит импульс\n");
    // Спал ли куб до импульса и на кадре после него; высота через 0,1 с.
    const auto kick = [](Rig& r) {
        r.floor(), r.cube({0, 0.11, 0});
        CubeBodies& bodies = r.start();
        r.run(120);
        const bool before = asleep(r, 1);
        bodies.applyImpulse(1, {{0, 8, 0}, {}}), r.run(1);
        const bool after = asleep(r, 1);
        return r.run(5), std::tuple{before, after, double(r.position(1).y)};
    };
    const double twinHeight = std::get<2>(twinOf(kick));
    Rig rig = rigOf(true);
    const auto [before, after, height] = kick(rig);
    CHECK(before, "куб не уснул за 2 с");
    CHECK(!after, "куб спит после импульса");
    expect("высота через 0,1 с после импульса 8 Н·с, м", height, 0.1 + 0.1 - kGravity * 0.1 * (0.1 + 1.0 / 240) / 2, 0.003);
    expect("она же против близнеца без сна, м", height, twinHeight, 1e-4);
}

void forceWakes() {
    std::printf("будит сила\n");
    Rig rig = rigOf(true);
    rig.floor(), rig.cube({0, 0.11, 0});
    CubeBodies& bodies = rig.start();
    rig.run(120);
    CHECK(asleep(rig, 1), "куб не уснул за 2 с");
    rig.run(6, [&] { bodies.applyForce(1, {{0, 2 * kMass * kGravity, 0}, {}}); });
    CHECK(!asleep(rig, 1), "куб спит под силой");
    expect("скорость после шести кадров силы 2 m g, м/с", rig.velocity(1).y, kGravity * 0.1, 0.01 * kGravity * 0.1);
}

void poseWakes() {
    std::printf("будит перенос\n");
    for (const Vector3 to : {Vector3{1, 0.1, 0}, Vector3{0, 20, 0}}) { // на пол рядом и в воздух, где у куба нет ни одной пары
        Rig rig = rigOf(true);
        rig.floor();
        const int lower = rig.cube({0, 0.1, 0}), upper = rig.cube({0, 0.3, 0}), witness = rig.cube({3, 0.1, 0});
        CubeBodies& bodies = rig.start();
        rig.run(120);
        CHECK(sleepers(rig) == 3, "стопка и свидетель не уснули за 2 с: спят %d", sleepers(rig));
        const std::array<float, 7> still = poseOf(rig, witness);
        bodies.setPose(lower, to, {});
        rig.run(1);
        CHECK(!asleep(rig, upper), "верхний куб спит в воздухе");
        CHECK(asleep(rig, witness), "свидетель проснулся от чужого переноса");
        rig.run(59);
        expect("высота верхнего куба через секунду после переноса нижнего, м", rig.position(upper).y, 0.1, 0.003);
        CHECK(asleep(rig, witness) && poseOf(rig, witness) == still, "свидетель сдвинулся или проснулся");
    }
}

void touchWakes() {
    std::printf("будит касание\n");
    struct Fall {
        int asleepBefore, asleepAtTouch = 0, asleepAtEnd = 0; // спит тел: перед падением, через 23 кадра и через 3 с
        double height[4] = {};
    };
    const auto drop = [](Rig& r) {
        r.floor();
        for (const double y : {0.1, 0.3, 0.5, 1.2}) r.cube({0, y, 0});
        CubeBodies& bodies = r.start();
        r.run(120, [&] { bodies.applyForce(4, {{0, kMass * kGravity, 0}, {}}); });
        Fall fall{sleepers(r)};
        r.run(23), fall.asleepAtTouch = sleepers(r);
        r.run(157), fall.asleepAtEnd = sleepers(r);
        for (int body = 1; body <= 4; ++body) fall.height[body - 1] = r.position(body).y;
        return fall;
    };
    const Fall twin = twinOf(drop);
    Rig rig = rigOf(true);
    const Fall fall = drop(rig);
    CHECK(fall.asleepBefore == 3, "стопка под висящим кубом не уснула: спят %d", fall.asleepBefore);
    CHECK(fall.asleepAtTouch == 0, "после касания спят %d", fall.asleepAtTouch);
    CHECK(fall.asleepAtEnd == 4, "через 3 с после падения спят %d из 4", fall.asleepAtEnd);
    for (int k = 0; k < 4; ++k) expect("высота куба стопки против близнеца без сна, м", fall.height[k], twin.height[k], 1e-3);
}

void ledWakes() {
    std::printf("будит ведомая площадка\n");
    Rig rig = rigOf(true);
    const int deck = rig.ledBox({0.5, 0.05, 0.5}, {0, 0.95, 0}), rider = rig.cube({0, 1.1, 0});
    CubeBodies& bodies = rig.start();
    rig.run(120);
    CHECK(asleep(rig, rider), "куб на стоящей площадке не уснул за 2 с");
    bodies.setVelocity(deck, {0, 0.2, 0}, {});
    rig.run(60);
    CHECK(!asleep(rig, rider), "куб спит на идущей площадке");
    expect("куб над площадкой, пошедшей вверх, м", rig.position(rider).y - rig.position(deck).y, 0.15, 0.002);
    expect("его скорость, м/с", rig.velocity(rider).y, 0.2, 0.002);
}

void slowLedStaysAwake() {
    std::printf("медленная ведомая площадка\n");
    Rig rig = rigOf(true);
    const int deck = rig.ledBox({0.5, 0.05, 0.5}, {0, 0.95, 0}), rider = rig.cube({0, 1.1, 0});
    rig.start().setVelocity(deck, {0, 0.02, 0}, {});
    rig.run(180);
    CHECK(!asleep(rig, deck) && !asleep(rig, rider), "идущая площадка или куб на ней спят");
    expect("путь площадки, идущей 0,02 м/с, за 3 с, м", rig.position(deck).y - 0.95, 0.06, 1e-4);
    expect("куб над ней, м", rig.position(rider).y - rig.position(deck).y, 0.15, 0.002);
}

void floorWakes() {
    std::printf("будит опущенный пол\n");
    Rig rig = rigOf(true);
    const int floor = rig.floor(), cube = rig.cube({0, 0.1, 0});
    CubeBodies& bodies = rig.start();
    rig.run(120);
    CHECK(asleep(rig, cube), "куб не уснул за 2 с");
    bodies.setPose(floor, {0, -1, 0}, {});
    rig.run(90);
    expect("высота куба на полу, опущенном на 0,5 м, м", rig.position(cube).y, -0.4, 0.003);
}

void heapSleeps() {
    std::printf("куча\n");
    struct Heap {
        int asleepBefore;         // спит кубов через 4 с
        bool columnAwake = false; // на кадре после импульса не спят ни верхний угловой куб, ни три под ним
        int asleepAtEnd = 0;      // ещё через 4 с
        std::vector<Vector3> places;
    };
    const auto pile = [](Rig& r) {
        r.floor();
        for (int k = 0; k < 100; ++k) r.cube({0.205 * (k % 5 - 2), 0.1 + 0.2 * (k / 25), 0.205 * (k / 5 % 5 - 2)});
        CubeBodies& bodies = r.start();
        r.run(240);
        Heap heap{sleepers(r)};
        bodies.applyImpulse(100, {{0, 4, 0}, {}}), r.run(1);
        heap.columnAwake = !asleep(r, 100) && !asleep(r, 75) && !asleep(r, 50) && !asleep(r, 25);
        r.run(239), heap.asleepAtEnd = sleepers(r);
        for (int body = 1; body <= 100; ++body) heap.places.push_back(r.position(body));
        return heap;
    };
    const Heap twin = twinOf(pile);
    Rig rig = rigOf(true);
    const Heap heap = pile(rig);
    CHECK(heap.asleepBefore == 100, "куча не уснула за 4 с: спят %d из 100", heap.asleepBefore);
    CHECK(heap.columnAwake, "куб под импульсом или кубы под ним спят");
    CHECK(heap.asleepAtEnd == 100, "куча не уснула снова: спят %d из 100", heap.asleepAtEnd);
    double apart = 0;
    for (size_t k = 0; k < 100; ++k) apart = std::max(apart, double((heap.places[k] - twin.places[k]).length()));
    expect("наибольшее расхождение мест кубов с близнецом без сна, м", apart, 0, 0.002);
}

void steadyMotion() {
    std::printf("ровный ход и поворот на месте\n");
    struct Glide {
        bool asleep;
        double path, halfTurnCosine, speed; // путь по x, м; w поворота; скорость в конце, м/с
    };
    // Куб без трения на полу, верх которого — y = −0,1 (центр куба — в начале координат), 3 с со скоростью velocity и вращением spin.
    const auto glide = [](Vector3 velocity, Vector3 spin) {
        Rig rig = rigOf(true);
        rig.add(Body::box({5, 0.5, 5}, 0, {0, -0.6, 0}));
        const int cube = rig.cube({0, 0, 0});
        rig.bodies[size_t(cube)].friction = 0;
        rig.start().setVelocity(cube, velocity, spin);
        rig.run(180);
        return Glide{asleep(rig, cube), rig.position(cube).x, rig.orientation(cube).w, rig.velocity(cube).length()};
    };
    const Glide fast = glide({0.1, 0, 0}, {}), turning = glide({}, {0, 1, 0}), slow = glide({0.03, 0, 0}, {});
    CHECK(!fast.asleep, "куб, идущий 0,1 м/с, уснул");
    expect("путь куба, идущего 0,1 м/с, за 3 с, м", fast.path, 0.3, 1e-3);
    CHECK(!turning.asleep, "куб, вращающийся на месте 1 рад/с, уснул");
    expect("cos половины угла его поворота за 3 с", turning.halfTurnCosine, 0.0707372, 0.002);
    CHECK(slow.asleep && slow.speed == 0, "куб, идущий 0,03 м/с, не уснул или не встал: скорость %g м/с", slow.speed);
    expect("путь до сна куба, идущего 0,03 м/с, м", slow.path, 0.0155, 1e-3);
}

void overflowNeighbourSleeps() {
    std::printf("пары сверх 64 цветов рядом со спящим островом\n");
    Rig rig = rigOf(true);
    rig.floor();
    // Плита с сотней кубов в точке x; ответ — номер плиты, кубы — следующие сто тел.
    const auto table = [&](double x) {
        const int plate = rig.add(Body::box({1.15, 0.05, 1.15}, 1000, {x, 0.05, 0}));
        for (int k = 0; k < 100; ++k) rig.cube({x + 0.22 * (k % 10 - 4.5), 0.2, 0.22 * (k / 10 - 4.5)});
        return plate;
    };
    const int left = table(-3), right = table(3);
    CubeBodies& bodies = rig.start();
    rig.run(240);
    CHECK(sleepers(rig) == 202, "две плиты с кубами за 4 с: спят %d из 202", sleepers(rig));
    std::vector<std::array<float, 7>> poses;
    for (int body = right; body <= right + 100; ++body) poses.push_back(poseOf(rig, body));
    bodies.applyImpulse(left + 1, {{0, 8, 0}, {}});
    int awake = 0, moved = 0; // тел правого острова за 30 кадров: не спало, сдвинулось
    double fastest = 0;       // наибольшая их скорость, м/с и рад/с
    for (int frame = 0; frame < 30; ++frame) {
        rig.run(1);
        for (int body = right; body <= right + 100; ++body) {
            awake += !asleep(rig, body), moved += poseOf(rig, body) != poses[size_t(body - right)];
            fastest = std::max({fastest, double(rig.velocity(body).length()), double(rig.spin(body).length())});
        }
    }
    CHECK(!asleep(rig, left), "левая плита спит после импульса её кубу");
    CHECK(awake == 0 && moved == 0, "правый остров: не спало %d, сдвинулось %d (тел × кадров)", awake, moved);
    CHECK(fastest == 0, "скорость тела спящего острова не ноль: %g", fastest);
}

void compoundsSettle() {
    std::printf("сложные тела затихают\n");
    Rig rig = rigOf(true);
    rig.floor();
    const Body kinds[] = {kp::gpu::scenes::stool(), kp::gpu::scenes::jack(), kp::gpu::scenes::corner(), kp::gpu::scenes::torus()};
    for (int k = 0; k < 12; ++k) { // виды и повороты — как у тел 4648…4659 сцены shapes: тело 4650 там вращалось на полу
        const int i = 4648 + k;
        Body body = kinds[i % 4];
        body.position = {0.8 * k - 4.4, 0.4, 0};
        body.orientation = Quaternion::fromRotationVector({Real(0.37) * Real(i % 7), Real(0.61) * Real(i % 11), Real(0.23) * Real(i % 5)}) * body.orientation;
        rig.add(body);
    }
    rig.start(), rig.run(360);
    for (int k = 1; k <= 12; ++k)
        CHECK(asleep(rig, k), "тело %d за 6 с не уснуло: центр %.4f м/с, вращение %.3f рад/с", k, double(rig.velocity(k).length()), double(rig.spin(k).length()));
}

// Столб из count кубов на полу — тела 1…count снизу вверх, — простоявший frames кадров.
CubeBodies& columnOf(Rig& rig, int count, int frames) {
    rig.floor();
    for (int k = 0; k < count; ++k) rig.cube({0, 0.1 + 0.2 * k, 0});
    CubeBodies& bodies = rig.start();
    return rig.run(frames), bodies;
}
std::array<double, 6> heightsOf(const Rig& rig) {
    std::array<double, 6> heights;
    for (int k = 0; k < 6; ++k) heights[size_t(k)] = rig.position(k + 1).y;
    return heights;
}

void wakeSpreads() {
    std::printf("сон по телам: волна пробуждения в два слоя\n");
    // Импульс верхнему кубу столба из шести: кто не спит на следующем кадре и высоты через 4 с.
    const auto toss = [](Rig& r) {
        CubeBodies& bodies = columnOf(r, 6, 180);
        bodies.applyImpulse(6, {{0, 4, 0}, {}}), r.run(1);
        std::array<bool, 6> awake;
        for (int k = 0; k < 6; ++k) awake[size_t(k)] = !asleep(r, k + 1);
        return r.run(240), std::pair{awake, heightsOf(r)};
    };
    Rig exact = rigOf(true), rig = rigOf(true, 2); // тот же сон, но остров будят целиком: от него и мерится приближение
    exact.settings.rigidPairs = rig.settings.rigidPairs = 0; // сон по телам оседает на пружинах (1,5 мм на слой) и рядом с жёстким островом
    const std::array<double, 6> twin = toss(exact).second;
    const auto [awake, heights] = toss(rig);
    CHECK(awake == (std::array<bool, 6>{false, false, false, true, true, true}), "после импульса верхнему кубу не спят не три верхних");
    CHECK(sleepers(rig) == 6, "через 4 с спят %d из 6", sleepers(rig));
    for (int k = 0; k < 6; ++k) expect("высота куба столба против пробуждения острова целиком, м", heights[size_t(k)], twin[size_t(k)], 0.003);
    for (int k = 1; k < 6; ++k) expect("зазор между соседними кубами столба, м", heights[size_t(k)] - heights[size_t(k - 1)], 0.19875, 0.00175);
}

void supportLeaves() {
    std::printf("сон по телам: выбитая опора\n");
    // Нижний куб столба из шести унесён на 3 м вбок: высоты через 2 с.
    const auto pull = [](Rig& r) {
        CubeBodies& bodies = columnOf(r, 6, 180);
        bodies.setPose(1, {3, 0.1, 0}, {});
        return r.run(120), heightsOf(r);
    };
    const std::array<double, 6> twin = twinOf(pull);
    Rig rig = rigOf(true, 2);
    const std::array<double, 6> heights = pull(rig);
    for (int k = 1; k < 6; ++k) expect("высота куба столба без опоры против близнеца без сна, м", heights[size_t(k)], twin[size_t(k)], 0.003);
}

void pileTakesHit() {
    std::printf("сон по телам: удар по куче\n");
    // Куча 5 × 5 × 4 спит, куб висит на силе m g в 5 см над её серединой; отпущен — места всех тел через 4 с.
    const auto hit = [](Rig& r) {
        r.floor();
        for (int k = 0; k < 100; ++k) r.cube({0.205 * (k % 5 - 2), 0.1 + 0.2 * (k / 25), 0.205 * (k / 5 % 5 - 2)});
        const int ball = r.cube({0, 0.95, 0});
        CubeBodies& bodies = r.start();
        r.run(240, [&] { bodies.applyForce(ball, {{0, kMass * kGravity, 0}, {}}); });
        r.run(240);
        std::vector<Vector3> places;
        for (int k = 1; k <= 101; ++k) places.push_back(r.position(k));
        return places;
    };
    const std::vector<Vector3> twin = twinOf(hit);
    Rig rig = rigOf(true, 2);
    const std::vector<Vector3> places = hit(rig);
    double apart = 0;
    for (size_t k = 0; k < places.size(); ++k) apart = std::max(apart, double((places[k] - twin[k]).length()));
    CHECK(sleepers(rig) == 101, "через 4 с после удара спят %d из 101", sleepers(rig));
    expect("наибольшее расхождение мест с близнецом без сна, м", apart, 0, 0.005);
}

void rowPushed() {
    std::printf("сон по телам: ряд кубов\n");
    // Восемь спящих кубов без трения вплотную в ряд, первому — 1 м/с вдоль ряда: средняя скорость ряда через полсекунды, м/с.
    const auto push = [](int depth) {
        Rig rig = rigOf(true, depth);
        rig.floor();
        for (int k = 0; k < 8; ++k) rig.bodies[size_t(rig.cube({0.2 * k, 0.1, 0}))].friction = 0;
        CubeBodies& bodies = rig.start();
        rig.run(120);
        bodies.setVelocity(1, {1, 0, 0}, {});
        rig.run(30);
        double mean = 0;
        for (int k = 1; k <= 8; ++k) mean += rig.velocity(k).x / 8;
        return mean;
    };
    expect("средняя скорость ряда, остров будят целиком, м/с", push(0), 0.125, 0.0025);
    std::printf("  %-74s %12.7f   дыра: точно 0,1250000 — толчок дальше двух слоёв гаснет\n", "средняя скорость ряда, будят два слоя, м/с", push(2));
}

void jointedStaysAwake() {
    std::printf("тело с сочленением не спит\n");
    Rig rig = rigOf(true);
    rig.floor();
    const int a = rig.cube({0, 0.1, 0}), b = rig.cube({0.4, 0.1, 0}), free = rig.cube({3, 0.1, 0});
    rig.joints.add(BallAndSocketJoint(a, rig.bodies[size_t(a)], b, rig.bodies[size_t(b)], {0.2, 0.1, 0}));
    rig.start(), rig.run(180);
    CHECK(!asleep(rig, a) && !asleep(rig, b), "тело с сочленением спит");
    CHECK(asleep(rig, free), "свободный куб не уснул за 3 с");
}

void refusals() {
    std::printf("отказ\n");
    Rig rig = rigOf(true);
    rig.floor(), rig.cube({0, 0.1, 0}), rig.settings.islandPairs = 0, rig.settings.rigidPairs = 0;
    bool refused = false;
    try {
        rig.start();
    } catch (const std::runtime_error& error) {
        refused = true, std::printf("  отказ: %s\n", error.what());
    }
    CHECK(refused, "сон без островов принят без отказа");
}

} // namespace

int main() {
    fallsAsleep(), impulseWakes(), forceWakes(), poseWakes(), touchWakes(), ledWakes(), slowLedStaysAwake(), floorWakes(), heapSleeps(), steadyMotion(), overflowNeighbourSleeps(), compoundsSettle(), wakeSpreads(), supportLeaves(), pileTakesHit(), rowPushed(), jointedStaysAwake(), refusals();
    std::printf("сон массового режима: проверок %d, отказов %d\n", kp::test::checks, kp::test::failures);
    return kp::test::failures;
}
