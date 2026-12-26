// Прибор: полная таблица случаев контакта двух тел. Оси таблицы независимы:
//   чем касается тело A  — 15 вариантов: каждая фигура каждым своим элементом;
//   чего касается у B    — те же 15;
//   отношение размеров   — A впятеро меньше B, равны, впятеро больше;
//   режим                — покой, склон, волчок и удары на четырёх скоростях, по неподвижному и
//                          по свободному телу.
// Клетка — одно сочетание значений всех осей, перебираются все. Внутри клетки случайны поворот
// вокруг нормали, смещение и наклон; первая проба — точное совмещение элементов: грань строго
// на грани, вершина строго в вершину. Именно вырожденные положения ломают геометрию.
//
// Мерки у всех клеток одни и не требуют знать ответ заранее:
//   перекрытие     — тела не входят друг в друга;
//   энергия        — при нулевом восстановлении механическая энергия не растёт: мерка — наибольший
//                    подъём над самым низким уровнем, до которого она уже опускалась. Сумма всех
//                    приращений не годится: у свободно вращающегося несимметричного тела энергия
//                    колеблется в пределах 10⁻⁴ и не растёт, а сумма набирала вдвое больше порога
//                    без единого контакта. Из подъёма вычитается работа выталкивания из допуска
//                    перекрытия, m g · 2δ: движок вправе поднять тело на глубину, на которую
//                    вправе его впустить;
//   импульс, момент — пара свободных тел без тяжести сохраняет импульс и момент импульса;
//   пролёт         — тело, пущенное элементом в элемент, обязано удариться; если удара нет,
//                    решает эталон — тот же движок с шагом, за который тело сдвигается на 2 мм;
//   покой          — тело, поставленное устойчиво, через секунду стоит там же;
//   числа          — в состоянии нет бесконечностей и «не чисел»;
//   конец шага     — в шаге не больше 10 000 отрезков, и движок не остановил его сам.

#include "collision/ContactPair.hpp"
#include "collision/narrowphase/ClosestPoints.hpp"
#include "world/StepObserver.hpp"
#include "world/World.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

using namespace kp;

namespace {

double uniform(std::uint64_t& state) { // детерминированный генератор, [0, 1)
    state = state * 6364136223846793005ull + 1442695040888963407ull;
    return double(state >> 11) / double(1ull << 53);
}

// --- Оси таблицы ---------------------------------------------------------------------------------

enum Shape { Ball, CapsuleShape, SharpCylinder, RoundedCylinder, Brick, Hull };
const char* kShapes[] = {"шар", "капсула", "цилиндр", "скругл. цилиндр", "брусок", "оболочка"};

// Элемент поверхности, которым тело касается: грань — плоский участок, ребро — прямое ребро
// многогранника или кромка торца цилиндра, вершина, бок — образующая цилиндра или капсулы,
// выпуклость — шар и конец капсулы.
enum Element { Face, Edge, Vertex, Side, Bulge };
const char* kElements[] = {"грань", "ребро", "вершина", "бок", "выпуклость"};

struct Variant {
    Shape shape;
    Element element;
};
const Variant kVariants[] = {{Ball, Bulge},
                             {CapsuleShape, Bulge},
                             {CapsuleShape, Side},
                             {SharpCylinder, Face},
                             {SharpCylinder, Edge},
                             {SharpCylinder, Side},
                             {RoundedCylinder, Face},
                             {RoundedCylinder, Edge},
                             {RoundedCylinder, Side},
                             {Brick, Face},
                             {Brick, Edge},
                             {Brick, Vertex},
                             {Hull, Face},
                             {Hull, Edge},
                             {Hull, Vertex}};
const int kVariantCount = sizeof kVariants / sizeof *kVariants;

const Real kSizes[] = {Real(0.2), 1, 5};
const char* kSizeNames[] = {"A впятеро меньше", "размеры равны", "A впятеро больше"};

struct Regime {
    const char* name;
    Vector3 gravity;
    Real clearance; // зазор между телами в начале, м
    Real speed;     // скорость A навстречу B, м/с
    Real spin;      // угловая скорость A, рад/с
    bool spinAboutNormal, freeTarget;
    int steps; // шагов по 1/60 с
};
const Real kTouching = Real(0.5) * kContactDistance;
const Vector3 kDown{0, Real(-9.81), 0}, kSlope{Real(5.6268), Real(-8.0359), 0}; // склон 35°: tg 35° = 0,70 > трения 0,5
const Regime kRegimes[] = {
    {"покой", kDown, kTouching, 0, 0, false, false, 60},
    {"склон 35°", kSlope, kTouching, 0, 0, false, false, 60},
    {"волчок 20 рад/с", kDown, kTouching, 0, 20, true, false, 60},
    {"удар 1 м/с", {}, Real(0.5), 1, 0, false, false, 60},
    {"удар 100 м/с", {}, Real(0.5), 100, 0, false, false, 5},
    {"удар 10 км/с", {}, Real(0.5), 10000, 0, false, false, 5},
    {"удар 1 м/с с вращением", {}, Real(0.5), 1, 30, false, false, 60},
    {"удар 1 м/с, B свободно", {}, Real(0.5), 1, 0, false, true, 60},
    {"удар 100 м/с, B свободно", {}, Real(0.5), 100, 0, false, true, 5},
    {"удар 10 км/с, B свободно", {}, Real(0.5), 10000, 0, false, true, 5},
    {"удар с вращением, B свободно", {}, Real(0.5), 1, 30, false, true, 60},
};
const int kRegimeCount = sizeof kRegimes / sizeof *kRegimes;

// --- Тела и их элементы --------------------------------------------------------------------------

Body make(Shape shape, Real s, Real density, std::uint64_t& random) {
    std::vector<Vector3> points;
    switch (shape) {
    case Ball: return Body::sphere(Real(0.25) * s, density);
    case CapsuleShape: return Body::capsule(Real(0.25) * s, Real(0.1) * s, density);
    case SharpCylinder: return Body::cylinder(Real(0.2) * s, Real(0.25) * s, density);
    case RoundedCylinder: return Body::cylinder(Real(0.2) * s, Real(0.25) * s, density, {}, Real(0.03) * s);
    case Brick: return Body::box({Real(0.25) * s, Real(0.15) * s, Real(0.2) * s}, density);
    default:
        for (int k = 0; k < 12; ++k)
            points.push_back({s * Real(0.5 * uniform(random) - 0.25), s * Real(0.4 * uniform(random) - 0.2),
                              s * Real(0.3 * uniform(random) - 0.15)});
        return Body::hull(points, density);
    }
}

Vector3 unit(Vector3 v) { return (1 / v.length()) * v; }

// Точка элемента и направление наружу в ней, в осях тела.
struct Spot {
    Vector3 point, outward;
};
Spot spotOf(const Body& body, Element element, std::uint64_t& random) {
    if (const auto* hull = dynamic_cast<const ConvexHull*>(body.shape.get())) {
        const auto pick = [&](size_t count) { return size_t(uniform(random) * double(count)); };
        if (element == Face) {
            const ConvexHull::Face& face = hull->faces()[pick(hull->faces().size())];
            Vector3 centre;
            for (int v : face.loop) centre += (Real(1) / Real(face.loop.size())) * hull->vertices()[size_t(v)];
            return {centre, face.normal};
        }
        if (element == Edge) {
            const ConvexHull::Edge& edge = hull->edges()[pick(hull->edges().size())];
            return {Real(0.5) * (hull->vertices()[size_t(edge.tail)] + hull->vertices()[size_t(edge.head)]),
                    unit(hull->faces()[size_t(edge.left)].normal + hull->faces()[size_t(edge.right)].normal)};
        }
        const int vertex = int(pick(hull->vertices().size()));
        Vector3 outward;
        for (const ConvexHull::Face& face : hull->faces())
            for (int v : face.loop)
                if (v == vertex) outward += face.normal;
        return {hull->vertices()[size_t(vertex)], unit(outward)};
    }
    // Круглые формы: бок — середина образующей; остальное — опорная точка ядра плюс радиус.
    if (element == Side) return {{body.shape->support({1, 0, 0}).x + body.shape->radius, 0, 0}, {1, 0, 0}};
    const Vector3 outward = element == Edge ? unit({1, 1, 0}) : Vector3{0, 1, 0};
    return {body.shape->support(outward) + body.shape->radius * outward, outward};
}

// Кратчайший поворот единичного вектора from в единичный to.
Quaternion turning(Vector3 from, Vector3 to) {
    const Real c = from.dot(to);
    const Vector3 axis = c > Real(-0.999999)
                             ? from.cross(to)
                             : unit(from.cross(std::fabs(from.x) < Real(0.9) ? Vector3{1, 0, 0} : Vector3{0, 1, 0}));
    return c > Real(-0.999999) ? Quaternion{1 + c, axis.x, axis.y, axis.z}.unit()
                               : Quaternion{0, axis.x, axis.y, axis.z};
}

// Ставит тело так, чтобы его элемент смотрел в сторону facing, а точка элемента была в точке at.
void place(Body& body, Spot spot, Vector3 facing, Vector3 at, Quaternion extraTurn) {
    body.orientation = (extraTurn * turning(body.orientation.rotate(spot.outward), facing) * body.orientation).unit();
    body.position = body.position + at - body.shapePose().point(spot.point);
}

// --- Одна проба ----------------------------------------------------------------------------------

constexpr int kTrials = 4; // проб на клетку

struct Cell {
    int a, b, size, regime;
};

double energy(const World& world) {
    double sum = 0;
    for (const Body& body : world.bodies())
        if (!body.hasInfiniteMass()) sum += kineticEnergyOf(body) - world.gravity.dot(body.position) / body.mass.inverseMass;
    return sum;
}

// У шага нет предела числа отрезков, поэтому он может не кончиться. Прибор обрывает шаг после
// kSegmentBudget отрезков и записывает нарушение «шаг без конца»: такой шаг либо не кончается
// вовсе, либо считается секундами. Пробы, оборванные на 200 000 отрезков, не кончались и там.
constexpr int kSegmentBudget = 10000;
struct Endless {};

struct DepthWatch final : StepObserver {
    double deepest = 0;
    int segments = 0; // в текущем шаге
    void after(StepStage stage, const World& world) override {
        if (stage != StepStage::Motion) return;
        deepest = std::fmax(deepest, overlapDepth(world.bodies()[0], world.bodies()[1]));
        if (++segments > kSegmentBudget) throw Endless{};
    }
};

struct Outcome {
    double deepest = 0; // наибольшее перекрытие, м
    double gain = 0;    // наибольший подъём энергии над уже достигнутым низшим уровнем, доля от её масштаба
    double linear = 0;  // уход импульса пары, доля
    double angular = 0; // уход момента импульса пары относительно начала координат, доля
    double drift = 0;   // скорость точек тела в конце, м/с
    int segments = 0;   // наибольшее число отрезков в шаге
    bool hit = false, finite = true, endless = false;
};

Outcome run(World world, Real dt, int steps) {
    DepthWatch watch;
    world.observer = &watch;
    const Body &target = world.bodies()[0], &body = world.bodies()[1];
    const Real reach = body.shape->boundingRadius() + target.shape->boundingRadius();
    const auto momenta = [&](Vector3& linear, Vector3& angular) {
        linear = angular = {};
        for (const Body& b : world.bodies())
            linear += b.linearMomentum, angular += b.angularMomentum + b.position.cross(b.linearMomentum);
    };
    const Vector3 before = body.linearMomentum;
    Vector3 linear0, angular0, linear, angular;
    momenta(linear0, angular0);
    const bool conserving = !target.hasInfiniteMass() && world.gravity.length() == 0;
    const auto finish = [&](Outcome& out) {
        momenta(linear, angular);
        if (conserving)
            out.linear = (linear - linear0).length() / linear0.length(),
            out.angular = (angular - angular0).length() / (linear0.length() * reach + angular0.length());
        out.deepest = watch.deepest;
        out.hit = (body.linearMomentum - before).length() > 1e-9 * (before.length() + 1e-300);
    };
    const double scale = kineticEnergyOf(body) +
                         world.gravity.length() * body.shape->boundingRadius() / body.mass.inverseMass;
    Outcome out;
    double lowest = energy(world); // самый низкий уровень энергии за пробу
    double weight = 0;             // вес подвижных тел, Н
    for (const Body& b : world.bodies())
        if (!b.hasInfiniteMass()) weight += double(world.gravity.length() / b.mass.inverseMass);
    const double pushOut = weight * 2 * double(kOverlap);
    for (int step = 0; step < steps; ++step) {
        watch.segments = 0;
        try {
            world.step(dt);
        } catch (Endless) {
            out.endless = true, out.segments = kSegmentBudget;
            finish(out);
            return out;
        }
        if (world.report().stalled) { // движок сам остановил шаг: тела заклинило
            out.endless = true, out.segments = std::max(out.segments, world.report().segments);
            finish(out);
            return out;
        }
        const double now = energy(world);
        out.gain = std::fmax(out.gain, (now - lowest - pushOut) / scale);
        lowest = std::fmin(lowest, now);
        out.segments = std::max(out.segments, world.report().segments);
    }
    finish(out);
    out.drift = body.linearVelocity().length() + body.angularVelocity().length() * body.shape->boundingRadius();
    out.finite = std::isfinite(double(energy(world) + body.position.length() + target.position.length()));
    return out;
}

// Устойчивый покой: плоская грань неподвижного тела, а на ней — грань, бок или шар. Оболочки
// случайны, центр масс у них может оказаться не над гранью, поэтому их покой не судится.
bool mustRest(Cell cell) {
    const Variant a = kVariants[cell.a], b = kVariants[cell.b];
    return cell.regime == 0 && b.element == Face && b.shape != Hull && a.shape != Hull &&
           (a.element == Face || a.element == Side || a.shape == Ball);
}

World scene(Cell cell, int trial, std::uint64_t& random) {
    const Regime& regime = kRegimes[cell.regime];
    const Variant va = kVariants[cell.a], vb = kVariants[cell.b];
    const Real size = kSizes[cell.size];
    World world;
    world.gravity = regime.gravity;
    Body target = make(vb.shape, 1, regime.freeTarget ? 1000 : 0, random);
    Body body = make(va.shape, size, 1000, random);
    const Spot onTarget = spotOf(target, vb.element, random), onBody = spotOf(body, va.element, random);

    // Первая проба — точное совмещение. В остальных — поворот вокруг нормали, смещение в двадцатую
    // долю меньшего тела и наклон: исчезающе малый у лежащих тел и в половине ударов, заметный —
    // в другой половине.
    const Real small = Real(0.05) * std::min(target.shape->boundingRadius(), body.shape->boundingRadius());
    const double twist = trial ? 6.283185307179586 * uniform(random) : 0, around = 6.283185307179586 * uniform(random);
    const double tilt = !trial ? 0
                               : std::pow(10.0, regime.speed > 0 && trial % 2 == 0 ? -6 + 5.5 * uniform(random)
                                                                                   : -16 + 7 * uniform(random));
    const Vector3 offset = trial ? small * Vector3{Real(2 * uniform(random) - 1), 0, Real(2 * uniform(random) - 1)}
                                 : Vector3{};
    place(target, onTarget, {0, 1, 0}, {}, {});
    place(body, onBody, {0, -1, 0}, offset + Vector3{0, 10 * (1 + size), 0},
          Quaternion::fromRotationVector(Real(tilt) * Vector3{Real(std::cos(around)), 0, Real(std::sin(around))}) *
              Quaternion::fromRotationVector({0, Real(twist), 0}));
    // Сдвиг вниз на (расстояние − зазор) оставляет между телами не меньше зазора.
    body.position.y -= closestPoints(*target.shape, target.shapePose(), *body.shape, body.shapePose()).distance -
                       regime.clearance;

    body.linearMomentum = {0, -regime.speed / body.mass.inverseMass, 0};
    const Vector3 spin = regime.spinAboutNormal
                             ? Vector3{0, regime.spin, 0}
                             : regime.spin * unit({Real(2 * uniform(random) - 1), Real(2 * uniform(random) - 1),
                                                   Real(2 * uniform(random) - 1)});
    const Vector3 local = body.orientation.rotateInverse(spin), inverse = body.mass.inverseInertia;
    body.angularMomentum = body.orientation.rotate({local.x / inverse.x, local.y / inverse.y, local.z / inverse.z});
    world.addBody(target);
    world.addBody(body);
    return world;
}

// --- Итог клетки и сводки ------------------------------------------------------------------------

struct Result {
    Outcome worst;
    int trials = 0, passed = 0, missed = 0; // пролёты сквозь тело и честные промахи
    bool judgedRest = false;

    // Пороги. Перекрытие — два допуска движка (kOverlap): внутри отрезка шага глубина вправе
    // превысить допуск ещё на один (EventSearch.cpp, crossingStart). Энергия — 10⁻⁴ её масштаба: для
    // лежащего тела это подъём на 10⁻⁴ его радиуса, 5–125 мкм, того же порядка, что порог
    // перекрытия; порог 10⁻⁶ был бы долями микрона — ниже допуска контакта. Импульсы — 10⁻⁹:
    // округление даёт 10⁻¹⁵, между ними пусто.
    bool overlapped() const { return worst.deepest > 2 * double(kOverlap); }
    bool gained() const { return worst.gain > 1e-4; }
    bool lostMomentum() const { return worst.linear > 1e-9; }
    bool lostSpin() const { return worst.angular > 1e-9; }
    bool drifted() const { return judgedRest && worst.drift > 1e-3; }
    bool bad() const {
        return passed || !worst.finite || worst.endless || overlapped() || gained() || lostMomentum() || lostSpin() ||
               drifted();
    }
};

Result measure(Cell cell, int trials) {
    const Regime& regime = kRegimes[cell.regime];
    std::uint64_t random = 2026 +
                           7919ull * std::uint64_t(((cell.a * kVariantCount + cell.b) * 3 + cell.size) * kRegimeCount +
                                                   cell.regime);
    Result result;
    result.judgedRest = mustRest(cell);
    result.trials = trials;
    for (int trial = 0; trial < trials; ++trial) {
        const World world = scene(cell, trial, random);
        const Outcome out = run(world, Real(1) / 60, regime.steps);
        Outcome& worst = result.worst;
        worst.deepest = std::fmax(worst.deepest, out.deepest), worst.gain = std::fmax(worst.gain, out.gain);
        worst.linear = std::fmax(worst.linear, out.linear), worst.angular = std::fmax(worst.angular, out.angular),
        worst.drift = std::fmax(worst.drift, out.drift);
        worst.segments = std::max(worst.segments, out.segments);
        worst.finite = worst.finite && out.finite, worst.endless = worst.endless || out.endless;
        if (regime.speed == 0 || out.hit || out.endless) continue;
        // Удара нет. Эталон идёт шагом, за который самая быстрая точка тела проходит 2 мм.
        const double fastest = regime.speed + regime.spin * world.bodies()[1].shape->boundingRadius();
        const int fine = int(std::ceil(regime.steps / 60.0 * fastest / 0.002));
        (run(world, Real(regime.steps / 60.0 / fine), fine).hit ? result.passed : result.missed) += 1;
    }
    return result;
}

// Мерка и сколько клеток её нарушают сейчас. Число может только убывать; цель — нули во всех строках.
struct Measure {
    const char* name;
    bool (*isBroken)(const Result&);
    int known;
};
const Measure kMeasures[] = {
    {"пролёт", [](const Result& r) { return r.passed > 0; }, 0},
    {"перекрытие > 0,02 мм", [](const Result& r) { return r.overlapped(); }, 0},
    {"энергия > 10⁻⁴", [](const Result& r) { return r.gained(); }, 574},
    {"импульс > 10⁻⁹", [](const Result& r) { return r.lostMomentum(); }, 0},
    {"момент импульса > 10⁻⁹", [](const Result& r) { return r.lostSpin(); }, 0},
    {"покой > 1 мм/с", [](const Result& r) { return r.drifted(); }, 0},
    {"не число", [](const Result& r) { return !r.worst.finite; }, 0},
    {"шаг без конца", [](const Result& r) { return r.worst.endless; }, 0},
};

std::string variantName(int v) {
    return std::string(kShapes[kVariants[v].shape]) + ": " + kElements[kVariants[v].element];
}

void printCell(Cell cell, const Result& r) {
    std::printf("%s | %s | %s | %s | пролётов %d промахов %d перекрытие %.4f мм энергия %.1e импульс %.1e момент %.1e "
                "покой %.1e м/с отрезков %d%s%s\n",
                variantName(cell.a).c_str(), variantName(cell.b).c_str(), kSizeNames[cell.size],
                kRegimes[cell.regime].name, r.passed, r.missed, 1e3 * r.worst.deepest, r.worst.gain, r.worst.linear,
                r.worst.angular, r.judgedRest ? r.worst.drift : 0.0, r.worst.segments,
                r.worst.finite ? "" : " НЕ ЧИСЛО", r.worst.endless ? " ШАГ БЕЗ КОНЦА" : "");
}

std::vector<Cell> allCells() {
    std::vector<Cell> cells;
    for (int a = 0; a < kVariantCount; ++a)
        for (int b = 0; b < kVariantCount; ++b)
            for (int size = 0; size < 3; ++size)
                for (int regime = 0; regime < kRegimeCount; ++regime) cells.push_back({a, b, size, regime});
    return cells;
}

// Клетки независимы, случайные числа клетки зависят только от её номера: ответ не зависит от числа потоков.
std::vector<Result> measureAll(const std::vector<Cell>& cells) {
    std::vector<Result> results(cells.size());
    std::atomic<size_t> next{0};
    std::vector<std::thread> workers;
    for (unsigned k = 0; k < std::max(1u, std::thread::hardware_concurrency()); ++k)
        workers.emplace_back([&] {
            for (size_t i = next++; i < cells.size(); i = next++) results[i] = measure(cells[i], kTrials);
        });
    for (std::thread& worker : workers) worker.join();
    return results;
}

} // namespace

// Без аргументов — счёт нарушений; с любым аргументом ещё и строка на каждую плохую клетку.
int main(int argc, char**) {
    const std::vector<Cell> cells = allCells();
    const std::vector<Result> results = measureAll(cells);
    if (argc > 1)
        for (size_t i = 0; i < cells.size(); ++i)
            if (results[i].bad()) printCell(cells[i], results[i]);
    std::printf("клеток %zu\n", cells.size());
    bool isWorse = false;
    for (const Measure& measure : kMeasures) {
        const int broken = int(std::count_if(results.begin(), results.end(), measure.isBroken));
        std::printf("  нарушений %4d, было %4d — %s%s\n", broken, measure.known, measure.name,
                    broken > measure.known ? "  ← ХУЖЕ" : "");
        isWorse = isWorse || broken > measure.known;
    }
    return isWorse ? 1 : 0;
}
