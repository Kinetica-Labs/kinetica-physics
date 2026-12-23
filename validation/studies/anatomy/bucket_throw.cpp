// Рывок вложенного ведра, как мышью в окне: вёдра «ведро в ведре в ведре» оседают 2 с, затем верхнему ведру задаётся
// горизонтальная скорость v или постоянная сила вбок, и сцена идёт ещё 1 с. Ведро 3 вложено в ведро 2 и выйти может только через край.
// Признак «сквозь стенку» — пересечение за кадр: 16 точек нижнего края ведра 3 (радиус 0,15 м) в осях ведра 2; точка,
// которая в прошлом кадре была внутри его наружной поверхности r(y) = 0,15 + 0,05 y / 0,3 ниже края, а в этом — снаружи
// ниже края, прошла сквозь стенку. Строка на шаг и скорость: v (м/с), наибольший уход центров (м), точек сквозь, итог.
#include "../../../examples/scenes/StandardScenes.h"
#include <math/WorkerPool.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <array>
#include <cmath>

using namespace kp;

namespace {
enum class Mode { M, K, exact };

// KP_SPLIT=n — кадр n полными шагами мира (с поиском касаний в каждом), подшаги делятся между ними: порядок Jolt (collision steps).
int splitOf()
{
    const char* split = std::getenv("KP_SPLIT");
    return split ? std::max(1, std::atoi(split)) : 1;
}

void frameStep(World& world, Real dt)
{
    for (int part = 0, parts = splitOf(); part < parts; ++part) world.step(dt / Real(parts));
}

void configure(World& world, Mode mode)
{
    world.realtime = mode != Mode::exact, world.box3d = mode == Mode::M, world.sleeping = false;
    world.soft.substeps = std::max(1, 8 / splitOf()), world.soft.contactUpdates = 4;
    if (const char* substeps = std::getenv("KP_SUBSTEPS")) world.soft.substeps = std::atoi(substeps); // на один шаг мира
    if (const char* passes = std::getenv("KP_RELAX")) world.soft.relaxIterations = std::atoi(passes); // проходов расслабления M за подшаг
    // KP_DIRECT=0 — K без жёсткого решения островков (все пары на пружинах): опыт «что защищает K».
    if (const char* rows = std::getenv("KP_DIRECT")) world.soft.directContactRows = std::atoi(rows);
    if (mode == Mode::M) world.soft.contactHertz = Real(60), world.soft.jointHertz = Real(120);
    if (const char* push = std::getenv("KP_PUSH")) world.soft.pushSpeed = Real(std::atof(push)); // м/с, опыт с пределом выталкивания
}

struct Outcome { double aside = 0; int crossings = 0; };

// Низ дна ведра в его осях, м: центры частей дна — на половине толщины 1 см.
double baseOf(const Body& bucket)
{
    double base = 1e9;
    for (int i = 0; i < bucket.partCount(); ++i) base = std::min(base, double((*bucket.parts)[size_t(i)].placement.position.y));
    return base - 0.005;
}

// Для каждой из 16 точек нижнего края upper: 1 — внутри lower ниже края, 2 — снаружи ниже края, 0 — выше края.
std::array<int, 16> ringSides(const Body& lower, const Body& upper)
{
    std::array<int, 16> sides{};
    const double lowerBase = baseOf(lower), upperBase = baseOf(upper);
    for (int k = 0; k < 16; ++k) {
        const double angle = 2 * 3.141592653589793 * k / 16;
        const Vector3 ring{Real(0.15 * std::cos(angle)), Real(upperBase), Real(0.15 * std::sin(angle))};
        const Vector3 world = upper.position + upper.orientation.rotate(ring);
        const Vector3 local = lower.orientation.rotateInverse(world - lower.position);
        const double height = double(local.y) - lowerBase, radius = std::sqrt(double(local.x * local.x + local.z * local.z));
        if (height > 0.3 || height < -0.05) continue;
        sides[size_t(k)] = radius > 0.15 + 0.05 * std::max(0.0, height) / 0.3 ? 2 : 1;
    }
    return sides;
}

// speed — рывок, м/с; push — постоянное ускорение силой вбок весь прогон, м/с² (мышь тянет пружиной каждый кадр).
Outcome jerk(const StandardScene& scene, Mode mode, double speed, double push)
{
    World world = scene.build();
    configure(world, mode);
    const Real dt = Real(1) / 60;
    for (int frame = 0; frame < 120; ++frame) world.step(dt);
    Body& top = world.body(BodyId(3));
    top.linearMomentum = (Real(speed) / top.mass.inverseMass) * Vector3{1, 0, 0};
    Outcome worst;
    std::array<int, 16> before = ringSides(world.bodies()[2], world.bodies()[3]);
    for (int frame = 0; frame < 60; ++frame) {
        Body& pulled = world.body(BodyId(3));
        if (push > 0) pulled.force += (Real(push) / pulled.mass.inverseMass) * Vector3{1, 0, 0};
        world.step(dt);
        const Vector3 middle = world.bodies()[2].position, upper = world.bodies()[3].position;
        const double dx = double(upper.x - middle.x), dz = double(upper.z - middle.z);
        worst.aside = std::max(worst.aside, std::sqrt(dx * dx + dz * dz));
        const std::array<int, 16> now = ringSides(world.bodies()[2], world.bodies()[3]);
        for (size_t k = 0; k < 16; ++k) worst.crossings += before[k] == 1 && now[k] == 2;
        before = now;
    }
    return worst;
}
// Тяга мышью, как в окне: привязь 8 Гц с критическим затуханием за центр ведра held, точка захвата уходит вбок на reach (м)
// за 0,5 с и держится 1,5 с. Пересечения стенок считаются у пар вёдер 1–2 и 2–3.
// Прогноз до прогона (2026-12-13): стенку продавливает примерно на (8/60)² ≈ 1,8 % растяжения привязи; стенка 1 см —
// M проходит сквозь при reach от 0,6 м, точный — никогда. Замер (стенд, 1 поток): M, ведро 3 — сквозь при 0,3 и 2 м
// (по 4 точки), не при 0,6 и 1 м: прогноз «глубина ∝ тяге» неверен; ведро 2 — 0; K и точный — 0.
// Через край и вниз (как на снимке пользователя 2026-12-13): M — застряли ведро 2 при 1 и 2 м (17 и 20 мм), ведро 3 при 0,6 м
// (14 мм); K — чисто во всех 16 опытах.
// Наибольшая глубина входа соседних вёдер друг в друга по контактам последнего шага, м.
double bucketDepth(const World& world)
{
    double depth = 0;
    for (const ContactPair& pair : StepObserver::contactPairs(world)) {
        if (std::min(pair.a, pair.b) < 1 || std::abs(pair.a - pair.b) != 1) continue;
        for (int i = 0; i < pair.manifold.count; ++i) depth = std::max(depth, -double(pair.manifold.points[size_t(i)].separation));
    }
    return depth;
}

// Путь глубины во время тяги: кадр, где она впервые перешла половину толщины стенки (5 мм), и глубина кадром раньше.
struct Drag { int crossings = 0; double stuck = 0; int halfFrame = -1; double before = 0, at = 0, deepest = 0; int firmFrames = 0; };

// После тяги привязь отпускается, сцена идёт ещё 2 с; stuck — глубина входа вёдер друг в друга в конце, м (застряли — сантиметр).
// Точка захвата за кадр frame (кадр 1/60 с): смещение от начального места, м.
using CursorPath = Vector3 (*)(int frame, double size);

// Вбок на size за 0,5 с, дальше держать.
Vector3 sideways(int frame, double size) { return {Real(size * std::min(1.0, (frame + 1) / 30.0)), 0, 0}; }

double g_rimAside = 0.15; // м, вынос за край в overRim

// Как ведро 2 на снимке пользователя: вверх на 0,3 м, вбок на g_rimAside (за край ведра 1), затем вниз на size — по 0,5 с.
Vector3 overRim(int frame, double size)
{
    const double t = (frame + 1) / 30.0;
    const double up = 0.3 * std::min(1.0, t), aside = g_rimAside * std::clamp(t - 1, 0.0, 1.0), down = size * std::clamp(t - 2, 0.0, 1.0);
    return {Real(aside), Real(up - down), 0};
}

Drag tethered(const StandardScene& scene, Mode mode, int held, double size, CursorPath path)
{
    World world = scene.build();
    configure(world, mode);
    const Real dt = Real(1) / 60;
    for (int frame = 0; frame < 120; ++frame) frameStep(world, dt);
    int hand = 0;
    while (!world.bodies()[size_t(hand)].isStatic()) ++hand;
    const Body& body = world.bodies()[size_t(held)];
    const double mass = 1 / double(body.mass.inverseMass), omega = 2 * 3.14159265358979323846 * 8;
    const Vector3 grip = body.position;
    TetherJoint& tether = addTether(world, BodyId(hand), grip, BodyId(held), grip, Real(mass * omega * omega), Real(2 * mass * omega));
    const auto sides = [&] { return std::make_pair(ringSides(world.bodies()[1], world.bodies()[2]), ringSides(world.bodies()[2], world.bodies()[3])); };
    auto before = sides();
    int crossings = 0;
    Drag drag;
    double last = 0;
    // KP_MOUSE_CAP=n — сила пружины не больше n весов тела, как maxSpringForce = 100 m g у примеров Box3D (samples/sample.cpp:1281):
    // курсор не дальше n g / ω² от точки захвата.
    const char* cap = std::getenv("KP_MOUSE_CAP");
    const double reachLimit = cap ? std::atof(cap) * 9.81 / (omega * omega) : 1e9;
    for (int frame = 0; frame < 150; ++frame) {
        Vector3 target = grip + path(frame, size);
        const Vector3 held3 = world.bodies()[size_t(held)].position, pull = target - held3;
        if (double(pull.length()) > reachLimit) target = held3 + Real(reachLimit / double(pull.length())) * pull;
        tether.anchorA = world.body(BodyId(hand)).pose().localPoint(target);
        frameStep(world, dt);
        const double depth = bucketDepth(world);
        if (drag.halfFrame < 0 && depth > 0.005) drag.halfFrame = frame, drag.before = last, drag.at = depth;
        if (drag.halfFrame < 0 && depth > 0.0025) ++drag.firmFrames; // кадры в жёсткой полосе 2,5…5 мм до перехода
        drag.deepest = std::max(drag.deepest, depth), last = depth;
        const auto now = sides();
        for (size_t k = 0; k < 16; ++k)
            crossings += (before.first[k] == 1 && now.first[k] == 2) + (before.second[k] == 1 && now.second[k] == 2);
        before = now;
    }
    tether.stiffness = tether.damping = 0;
    for (int frame = 0; frame < 120; ++frame) frameStep(world, dt);
    drag.crossings = crossings, drag.stuck = bucketDepth(world);
    return drag;
}
} // namespace

int main()
{
    WorkerPool::shared().resize(1);
    for (const auto& scene : standardScenes()) {
        if (std::strcmp(scene.key, "buckets") != 0) continue;
        const std::pair<Mode, const char*> modes[] = {{Mode::M, "M"}, {Mode::K, "K"}, {Mode::exact, "точный"}};
        // KP_SWEEP=M|K — 54 движения «через край и вниз» (2 ведра × вынос 0,10/0,15/0,20 м × вниз 0,4…2,0 м): сколько застряли.
        if (const char* sweep = std::getenv("KP_SWEEP")) {
            const Mode mode = std::strcmp(sweep, "M") == 0 ? Mode::M : Mode::K;
            int stuck = 0, total = 0;
            // KP_SWEEP_SET=2 — проверочный набор, которого правки не видели: вынос 0,12/0,17/0,22 м, вниз 0,5…2,1 м.
            const bool second = std::getenv("KP_SWEEP_SET") && std::atoi(std::getenv("KP_SWEEP_SET")) == 2;
            // KP_SWEEP_SHIFT=м — сдвиг выноса: новые движения, на которых правка не выбиралась.
            const char* moved = std::getenv("KP_SWEEP_SHIFT");
            const double shift = (second ? 0.02 : 0.0) + (moved ? std::atof(moved) : 0), lower = second ? 0.5 : 0.4;
            for (int held : {2, 3})
                for (double aside : {0.10 + shift, 0.15 + shift, 0.20 + shift})
                    for (int step = 0; step < 9; ++step) {
                        g_rimAside = aside;
                        const double down = lower + 0.2 * step;
                        const Drag drag = tethered(scene, mode, held, down, overRim);
                        ++total, stuck += drag.stuck > 0.005;
                        if (drag.stuck > 0.005) std::printf("  застряли: ведро %d, вбок %.4f м, вниз %.1f м, %.1f мм; половина толщины на кадре %d: %.1f → %.1f мм, кадров в 2,5…5 мм %d, глубже всего %.1f мм\n",
                                                            held, aside, down, 1e3 * drag.stuck, drag.halfFrame, 1e3 * drag.before, 1e3 * drag.at, drag.firmFrames, 1e3 * drag.deepest);
                    }
            std::printf("%s: застряли %d из %d\n", sweep, stuck, total);
            return 0;
        }
        if (std::getenv("KP_TETHER")) {
            for (const auto& [mode, name] : modes)
                for (int held : {2, 3})
                    for (const auto& [path, label] : {std::pair<CursorPath, const char*>{sideways, "вбок"}, {overRim, "через край и вниз"}})
                        for (double size : {0.3, 0.6, 1.0, 2.0}) {
                            const Drag drag = tethered(scene, mode, held, size, path);
                            std::printf("мышь %-7s ведро %d  %-17s %.1f м  точек сквозь %2d  после отпускания вошли на %5.1f мм  %s\n", name, held, label,
                                        size, drag.crossings, 1e3 * drag.stuck, drag.stuck > 0.005 ? "ЗАСТРЯЛИ" : drag.crossings ? "сквозь на миг" : "чисто");
                            std::fflush(stdout);
                        }
            return 0;
        }
        for (const auto& [mode, name] : modes)
            for (const auto& [speed, push] : std::initializer_list<std::pair<double, double>>{
                     {0.5, 0}, {1, 0}, {2, 0}, {4, 0}, {6, 0}, {8, 0}, {0, 10}, {0, 30}, {0, 100}, {0, 300}}) {
                const Outcome result = jerk(scene, mode, speed, push);
                std::printf("%-7s рывок %4.1f м/с  сила %3.0f м/с²  уход %.3f м  точек сквозь %2d  %s\n", name, speed, push,
                            result.aside, result.crossings, result.crossings ? "СКВОЗЬ СТЕНКУ" : "не сквозь");
                std::fflush(stdout);
            }
        return 0;
    }
    return 1;
}
