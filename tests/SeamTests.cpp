// Пол, разрезанный по-разному, — один и тот же пол. Тело, которое едет вровень с верхом сплошного пола, швов не
// замечает. Пол из ящиков — набор выпуклых тел, у каждого есть боковые стенки, но стенка, которую закрывает сосед, —
// не поверхность, а внутренность пола: упираться в неё нельзя. Здесь один пол собран шестью способами (цельный,
// ящиками поперёк пути, вдоль него, клетками, составным телом поперёк и клетками), и шар, куб, капсула и цилиндр
// проезжают по нему под разными углами к шву. Эталон — ответ того же шага на цельном полу: потеря скорости и пройденный
// путь отличаются от него не больше чем на 1 %. Настоящие препятствия — ступенька, порог, уступ, щель — на разрезанном
// полу остаются препятствиями, а стоящие рядом ящики, которые могут двигаться, полом не считаются.
// Выпуклые тела не из брусков, шаров и круглых тел (призма) здесь не проверяются: их общий путь (examineIncidentPair)
// закрытых граней не знает.
// KP_SEAMS_TABLE=1 печатает строку на каждый заезд.
#include "Check.h"

#include <body/CompoundBodyBuilder.h>
#include <world/World.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <utility>
#include <vector>

namespace {
using namespace kp;

constexpr double kPi = 3.14159265358979323846;
constexpr Real kFrame = Real(1) / 60;
constexpr Real kCell = Real(0.5);                       // м: ящик разрезанного пола
constexpr Real kFloorBegin = -1, kFloorEnd = Real(3.5); // м: пол по оси x
constexpr Real kFloorHalfWidth = 3;                     // м: пол по оси z — от −3 до 3
constexpr Real kFloorHalfDepth = Real(0.25);            // м: верх пола — на высоте нуль
constexpr Real kStartX = Real(0.1);                     // м: откуда едет тело
constexpr double kPathLength = 2;                       // м: сколько тело проезжает по цельному полу
constexpr double kSpeedTolerance = 0.01;                // доля начальной скорости: потеря скорости как у цельного пола
constexpr double kPathTolerance = 0.01;                 // доля пути по цельному полу

enum class Cut { Solid, Across, Along, Grid, CompoundAcross, CompoundGrid };
constexpr Cut kCuts[] = {Cut::Solid, Cut::Across, Cut::Along, Cut::Grid, Cut::CompoundAcross, Cut::CompoundGrid};

const char* nameOf(Cut cut) {
    switch (cut) {
    case Cut::Solid: return "цельный";
    case Cut::Across: return "поперёк";
    case Cut::Along: return "вдоль";
    case Cut::Grid: return "клетками";
    case Cut::CompoundAcross: return "составной поперёк";
    case Cut::CompoundGrid: return "составной клетками";
    }
    return "";
}

bool isCutAcross(Cut cut) { return cut == Cut::Across || cut == Cut::Grid || cut == Cut::CompoundAcross || cut == Cut::CompoundGrid; }
bool isCutAlong(Cut cut) { return cut == Cut::Along || cut == Cut::Grid || cut == Cut::CompoundGrid; }
bool isCompound(Cut cut) { return cut == Cut::CompoundAcross || cut == Cut::CompoundGrid; }

// Что лежит на полу или вырезано из него.
enum class Relief {
    Flat,
    Step,      // плита высотой 5 см до конца пола, с x = 1,25 м
    Threshold, // планка 10 × 10 см поперёк пути, с x = 1,25 м
    Wall,      // плита высотой 30 см до конца пола, с x = 1,25 м
    Raised,    // сам пол с x = 1,5 м выше на 30 см: ящики разной высоты, стенка закрыта соседом лишь отчасти
    Slot       // щель шириной 40 см, с x = 1 м, сквозная: под ней пустота
};
const char* nameOf(Relief relief) {
    switch (relief) {
    case Relief::Flat: return "ровно";
    case Relief::Step: return "ступенька";
    case Relief::Threshold: return "порог";
    case Relief::Wall: return "стена";
    case Relief::Raised: return "уступ";
    case Relief::Slot: return "щель";
    }
    return "";
}
constexpr Real kReliefX = Real(1.25);
constexpr Real kSlotBegin = 1, kSlotEnd = Real(1.4);
constexpr Real kRaisedX = Real(1.5), kRaisedHeight = Real(0.3);

using Span = std::pair<Real, Real>;

// Куски отрезка [from, to]: по kCell, если он разрезан, иначе целиком; split — ещё одно место разреза. Вырез slot в куски не
// входит.
std::vector<Span> spansOf(Real from, Real to, bool isCut, std::optional<Span> slot, std::optional<Real> split) {
    std::vector<Real> breaks{from, to};
    if (split) breaks.push_back(*split);
    if (isCut)
        for (int k = int(std::ceil(double(from / kCell))); Real(k) * kCell < to; ++k)
            if (Real(k) * kCell > from) breaks.push_back(Real(k) * kCell);
    if (slot) breaks.insert(breaks.end(), {slot->first, slot->second});
    std::sort(breaks.begin(), breaks.end());
    std::vector<Span> spans;
    for (size_t i = 0; i + 1 < breaks.size(); ++i) {
        const bool isSlot = slot && breaks[i] >= slot->first && breaks[i + 1] <= slot->second;
        if (!isSlot && breaks[i + 1] > breaks[i]) spans.push_back({breaks[i], breaks[i + 1]});
    }
    return spans;
}

Body staticBox(Span x, Real top, Real bottom, Span z, Real friction) {
    Body box = Body::box({(x.second - x.first) / 2, (top - bottom) / 2, (z.second - z.first) / 2}, 0,
                         {(x.first + x.second) / 2, (top + bottom) / 2, (z.first + z.second) / 2});
    box.friction = friction;
    return box;
}

// Ящики пола: верх на нуле, разрез по cut; у уступа и щели пол режется ещё и по их краю.
std::vector<Body> floorPieces(Cut cut, Relief relief, Real friction) {
    const std::optional<Span> slot = relief == Relief::Slot ? std::optional<Span>(Span{kSlotBegin, kSlotEnd}) : std::nullopt;
    const std::optional<Real> split = relief == Relief::Raised ? std::optional<Real>(kRaisedX) : std::nullopt;
    std::vector<Body> pieces;
    for (const Span& x : spansOf(kFloorBegin, kFloorEnd, isCutAcross(cut), slot, split))
        for (const Span& z : spansOf(-kFloorHalfWidth, kFloorHalfWidth, isCutAlong(cut), std::nullopt, std::nullopt)) {
            const Real top = relief == Relief::Raised && x.first >= kRaisedX ? kRaisedHeight : Real(0);
            pieces.push_back(staticBox(x, top, -2 * kFloorHalfDepth, z, friction));
        }
    return pieces;
}

void addRelief(World& world, Relief relief, Real friction) {
    const Span wholeWidth{-kFloorHalfWidth, kFloorHalfWidth};
    if (relief == Relief::Step) world.addBody(staticBox({kReliefX, kFloorEnd}, Real(0.05), 0, wholeWidth, friction));
    if (relief == Relief::Wall) world.addBody(staticBox({kReliefX, kFloorEnd}, Real(0.3), 0, wholeWidth, friction));
    if (relief == Relief::Threshold)
        world.addBody(staticBox({kReliefX, kReliefX + Real(0.1)}, Real(0.1), 0, wholeWidth, friction));
}

void addFloor(World& world, Cut cut, Relief relief, Real friction) {
    const std::vector<Body> pieces = floorPieces(cut, relief, friction);
    if (isCompound(cut)) {
        world.addBody(CompoundBodyBuilder::compound(pieces));
    } else {
        for (const Body& piece : pieces) world.addBody(piece);
    }
    addRelief(world, relief, friction);
}

enum class Shape { Ball, Cube, BarrelCapsule, AxialCapsule, BarrelCylinder };

struct Mover {
    const char* name;
    Shape shape;
    double speed;    // м/с
    double friction; // трение пары
};
constexpr Mover kMovers[] = {{"шар катится 0,5 м/с", Shape::Ball, 0.5, 0.5},
                             {"шар катится 2 м/с", Shape::Ball, 2, 0.5},
                             {"шар катится 6 м/с", Shape::Ball, 6, 0.5},
                             {"куб скользит 2 м/с, трение 0,1", Shape::Cube, 2, 0.1},
                             {"куб скользит 3 м/с, трение 0,02", Shape::Cube, 3, 0.02},
                             {"куб скользит 6 м/с, трение 0,02", Shape::Cube, 6, 0.02},
                             {"капсула катится боком 2 м/с", Shape::BarrelCapsule, 2, 0.5},
                             {"капсула скользит вдоль оси 2 м/с", Shape::AxialCapsule, 2, 0.05},
                             {"цилиндр катится боком 2 м/с", Shape::BarrelCylinder, 2, 0.5}};

constexpr Real kSize = Real(0.1);           // м: радиус шара и полуребро куба
constexpr Real kCapsuleRadius = Real(0.05); // м
constexpr Real kCapsuleHalfLength = Real(0.1);

Real restHeight(Shape shape) { return shape == Shape::Ball || shape == Shape::Cube ? kSize : kCapsuleRadius; }

// Тело на полу в точке (x, z) со скоростью velocity; шар и капсула боком катятся без проскальзывания.
Body moverBody(const Mover& mover, Real x, Real z, Vector3 velocity) {
    Body body;
    const Vector3 at{x, restHeight(mover.shape), z};
    switch (mover.shape) {
    case Shape::Ball: body = Body::sphere(kSize, 1000, at); break;
    case Shape::Cube: body = Body::box({kSize, kSize, kSize}, 1000, at); break;
    case Shape::BarrelCylinder: body = Body::cylinder(kCapsuleHalfLength, kCapsuleRadius, 1000, at); break;
    case Shape::BarrelCapsule:
    case Shape::AxialCapsule: body = Body::capsule(kCapsuleHalfLength, kCapsuleRadius, 1000, at); break;
    }
    body.friction = Real(mover.friction);
    body.allowFastRotation = true; // шар на 6 м/с катится быстрее 47 рад/с, а предел поворота за кадр — другая тема
    body.linearMomentum = (1 / body.mass.inverseMass) * velocity;
    if (mover.shape == Shape::Ball)
        body.angularMomentum = (1 / body.mass.inverseInertia.x / kSize) * Vector3{velocity.z, 0, -velocity.x};
    if (mover.shape == Shape::BarrelCapsule || mover.shape == Shape::BarrelCylinder) {
        body.orientation = Quaternion::fromRotationVector({Real(kPi / 2), 0, 0}); // ось вдоль z
        body.angularMomentum = {0, 0, -velocity.x / kCapsuleRadius / body.mass.inverseInertia.y};
    }
    if (mover.shape == Shape::AxialCapsule) body.orientation = Quaternion::fromRotationVector({0, 0, -Real(kPi / 2)}); // ось вдоль x
    return body;
}

// Что стало с телом к концу заезда. Путь и увод — вдоль и поперёк начального направления.
struct Outcome {
    double speed = 0;    // м/с, по горизонтали
    double path = 0;     // м, к концу заезда
    double side = 0;     // м
    double farthest = 0; // м, наибольший путь за заезд
    double lowest = 0;   // м, самая низкая высота центра
    double height = 0;   // м, высота центра в конце
};

struct Ride {
    Mover mover;
    Cut cut;
    Relief relief = Relief::Flat;
    double degrees = 0; // угол пути к оси x; швы поперёк пути лежат вдоль z
    double lane = 0.13; // м, где по z проходит середина пути
    double seconds = 0; // 0 — время, за которое по цельному полу проезжается kPathLength
};

Outcome measure(const World& world, BodyId id, double dx, double dz, const Vector3& start) {
    const Body& body = world.body(id);
    const Vector3 velocity = body.linearVelocity();
    Outcome outcome;
    outcome.speed = std::hypot(double(velocity.x), double(velocity.z));
    outcome.path = double(body.position.x - start.x) * dx + double(body.position.z - start.z) * dz;
    outcome.side = -double(body.position.x - start.x) * dz + double(body.position.z - start.z) * dx;
    outcome.height = double(body.position.y);
    return outcome;
}

Outcome ride(const Ride& ride) {
    const double radians = ride.degrees * kPi / 180;
    const double dx = std::cos(radians), dz = std::sin(radians);
    World world;
    world.method = StepMethod::Realtime;
    addFloor(world, ride.cut, ride.relief, Real(ride.mover.friction));
    const Real z = Real(ride.lane - std::sin(radians) * kPathLength / 2);
    const Vector3 velocity{Real(ride.mover.speed * dx), 0, Real(ride.mover.speed * dz)};
    const BodyId id = world.addBody(moverBody(ride.mover, kStartX, z, velocity));
    const Vector3 start = world.body(id).position;

    const double seconds = ride.seconds > 0 ? ride.seconds : kPathLength / ride.mover.speed;
    Outcome outcome;
    outcome.lowest = double(start.y);
    for (int frame = 0; frame < int(std::ceil(seconds / double(kFrame))); ++frame) {
        world.step(kFrame);
        const Outcome now = measure(world, id, dx, dz, start);
        outcome.farthest = std::max(outcome.farthest, now.path);
        outcome.lowest = std::min(outcome.lowest, now.height);
    }
    const double farthest = outcome.farthest, lowest = outcome.lowest;
    outcome = measure(world, id, dx, dz, start);
    outcome.farthest = farthest;
    outcome.lowest = lowest;
    return outcome;
}

void print(const Ride& ride, const Outcome& outcome) {
    if (!std::getenv("KP_SEAMS_TABLE")) return;
    std::printf("%-34s %-18s %-9s %2.0f° z=%.2f | скорость %7.4f путь %7.4f увод %+8.4f дальше всего %7.4f ниже всего %+.3f\n",
                ride.mover.name, nameOf(ride.cut), nameOf(ride.relief), ride.degrees, ride.lane, outcome.speed,
                outcome.path, outcome.side, outcome.farthest, outcome.lowest);
}

struct Course {
    double degrees, lane;
};
// Два заезда по оси x (по оси шва вдоль пути и мимо неё) и два под углом к швам.
constexpr Course kCourses[] = {{0, 0.13}, {0, 0}, {30, 0.13}, {60, 0.13}};

// Потеря скорости и путь на разрезанном полу — как на цельном.
void seamsAreInvisible() {
    for (const Mover& mover : kMovers)
        for (const Course& course : kCourses) {
            Ride cell{mover, Cut::Solid, Relief::Flat, course.degrees, course.lane};
            const Outcome solid = ride(cell);
            print(cell, solid);
            for (const Cut cut : kCuts) {
                if (cut == Cut::Solid) continue;
                cell.cut = cut;
                const Outcome cutOutcome = ride(cell);
                print(cell, cutOutcome);
                CHECK(std::fabs(cutOutcome.speed - solid.speed) <= kSpeedTolerance * mover.speed,
                      "%s, пол «%s», %.0f°, z=%.2f: скорость %.4f м/с, на цельном полу %.4f (допуск %.1f %% от %.1f м/с)",
                      mover.name, nameOf(cut), course.degrees, course.lane, cutOutcome.speed, solid.speed,
                      100 * kSpeedTolerance, mover.speed);
                CHECK(std::fabs(cutOutcome.path - solid.path) <= kPathTolerance * solid.path,
                      "%s, пол «%s», %.0f°, z=%.2f: путь %.4f м, на цельном полу %.4f (допуск %.1f %%)", mover.name,
                      nameOf(cut), course.degrees, course.lane, cutOutcome.path, solid.path, 100 * kPathTolerance);
            }
        }
}

constexpr Mover kCubeAt3 = kMovers[4];
constexpr Mover kBallAt2 = kMovers[1];

// Порог, плита и уступ останавливают тело у самой стенки на любом разрезе — не раньше (на шве), не позже: путь центра до
// касания стенки — (x стенки − начало − полуребро), и передняя грань не уходит за неё дальше двух сантиметров. У уступа
// стенка — грань высокого ящика, которую низкий сосед закрывает лишь до своего верха: закрытой она не считается.
void realWallsStopAtTheWall() {
    const struct {
        Relief relief;
        Mover mover;
        Real wallX;
    } trials[] = {{Relief::Threshold, kCubeAt3, kReliefX}, {Relief::Wall, kCubeAt3, kReliefX},
                  {Relief::Wall, kBallAt2, kReliefX},      {Relief::Raised, kCubeAt3, kRaisedX},
                  {Relief::Raised, kBallAt2, kRaisedX}};
    for (const auto& trial : trials) {
        const double wall = double(trial.wallX - kStartX - kSize);
        for (const Cut cut : kCuts) {
            Ride cell{trial.mover, cut, trial.relief};
            cell.seconds = 1.5;
            const Outcome outcome = ride(cell);
            print(cell, outcome);
            CHECK(std::fabs(outcome.farthest - wall) <= 0.02, "%s, %s, пол «%s»: тело дошло до %.3f м, а стенка на %.3f",
                  nameOf(trial.relief), trial.mover.name, nameOf(cut), outcome.farthest, wall);
        }
    }
}

// Ступенька в 5 см ведёт себя на разрезанном полу как на цельном.
void stepActsAsOnSolidFloor() {
    Ride cell{kCubeAt3, Cut::Solid, Relief::Step};
    cell.seconds = 1.5;
    const Outcome solid = ride(cell);
    print(cell, solid);
    for (const Cut cut : kCuts) {
        cell.cut = cut;
        const Outcome outcome = ride(cell);
        print(cell, outcome);
        CHECK(std::fabs(outcome.speed - solid.speed) <= kSpeedTolerance * kCubeAt3.speed &&
                  std::fabs(outcome.path - solid.path) <= kPathTolerance * std::fabs(solid.path),
              "ступенька, пол «%s»: скорость %.4f, путь %.4f, на цельном полу %.4f и %.4f", nameOf(cut), outcome.speed,
              outcome.path, solid.speed, solid.path);
    }
}

// Щель шире тела роняет и шар, и куб на любом разрезе.
void realSlotDropsBodies() {
    for (const Mover& mover : {kBallAt2, kCubeAt3})
        for (const Cut cut : kCuts) {
            Ride cell{mover, cut, Relief::Slot};
            cell.seconds = 1.5;
            const Outcome outcome = ride(cell);
            print(cell, outcome);
            CHECK(outcome.height < -0.5, "щель, %s, пол «%s»: центр на высоте %.3f м, а упасть он должен", mover.name,
                  nameOf(cut), outcome.height);
        }
}

// Три стоящих рядом куба, которые могут двигаться, — не пол: удар по первому толкает и третий.
void movableCratesPushEachOther() {
    for (const Cut cut : kCuts) {
        World world;
        world.method = StepMethod::Realtime;
        addFloor(world, cut, Relief::Flat, Real(0.1));
        BodyId row[3];
        for (int k = 0; k < 3; ++k) {
            Body crate = Body::box({kSize, kSize, kSize}, 1000, {Real(1 + 0.2 * k), kSize, Real(0.13)});
            crate.friction = Real(0.1);
            row[k] = world.addBody(crate);
        }
        Mover pusher = kMovers[3];
        pusher.speed = 3;
        world.addBody(moverBody(pusher, kStartX, Real(0.13), {3, 0, 0}));
        for (int frame = 0; frame < 90; ++frame) world.step(kFrame);
        const double third = double(world.body(row[2]).position.x);
        CHECK(third > 1.4 + 0.1, "пол «%s»: третий куб сдвинулся с 1,40 до %.3f м — стоящие рядом кубы приняты за пол",
              nameOf(cut), third);
        const double gap = double(world.body(row[1]).position.x - world.body(row[0]).position.x) - 0.2;
        CHECK(gap > -0.005, "пол «%s»: первый куб вошёл во второй на %.1f мм", nameOf(cut), -1000 * gap);
    }
}

// Куб стоит вплотную к неподвижной стене, но может двигаться, поэтому его грань стену не закрывает: толчок не загонит
// его в стену глубже 5 мм.
void movableCrateStopsAtStaticWall() {
    for (const Cut cut : kCuts) {
        World world;
        world.method = StepMethod::Realtime;
        addFloor(world, cut, Relief::Flat, Real(0.1));
        world.addBody(staticBox({Real(1.2), Real(1.7)}, Real(0.4), 0, {-kFloorHalfWidth, kFloorHalfWidth}, Real(0.1)));
        Body crate = Body::box({kSize, kSize, kSize}, 1000, {Real(1.1), kSize, Real(0.13)});
        crate.friction = Real(0.1);
        const BodyId id = world.addBody(crate);
        Mover pusher = kMovers[3];
        pusher.speed = 3;
        world.addBody(moverBody(pusher, kStartX, Real(0.13), {3, 0, 0}));
        double farthest = 0;
        for (int frame = 0; frame < 90; ++frame) {
            world.step(kFrame);
            farthest = std::max(farthest, double(world.body(id).position.x));
        }
        CHECK(farthest < 1.1 + 0.005, "пол «%s»: куб, стоявший вплотную к стене, ушёл в неё до %.3f м (стена на 1,200 м)",
              nameOf(cut), farthest + 0.1);
    }
}

} // namespace

// Ящик пола, который начал подниматься (тело без массы с заданной скоростью), стеной стал: закрытые им грани соседей
// открываются, и куб, едущий к нему, упирается. Ящик начинает двигаться в нулевом кадре и в третьем, когда отметки
// закрытых граней уже посчитаны.
void risingNeighbourIsNotFloor() {
    const BodyId risingBox = BodyId(3); // ящик x ∈ [0,5; 1] разреза «поперёк»
    for (const int startFrame : {0, 3}) {
        World world;
        world.method = StepMethod::Realtime;
        addFloor(world, Cut::Across, Relief::Flat, Real(0.1));
        const BodyId cube = world.addBody(moverBody(kCubeAt3, kStartX, Real(0.13), {3, 0, 0}));
        double farthest = 0;
        for (int frame = 0; frame < 45; ++frame) {
            if (frame == startFrame) world.body(risingBox).drivenVelocity = {0, 5, 0};
            world.step(kFrame);
            farthest = std::max(farthest, double(world.body(cube).position.x - kStartX));
        }
        const double wall = 0.5 - kStartX - double(kSize);
        CHECK(farthest <= wall + 0.02, "ящик пола пошёл вверх в кадре %d: куб проехал %.3f м, а стенка на %.3f м",
              startFrame, farthest, wall);
    }
}

void seamTests() {
    seamsAreInvisible();
    realWallsStopAtTheWall();
    stepActsAsOnSolidFloor();
    realSlotDropsBodies();
    movableCratesPushEachOther();
    movableCrateStopsAtStaticWall();
    risingNeighbourIsNotFloor();
}
