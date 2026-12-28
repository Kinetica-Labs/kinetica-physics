#include "HardScenes.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

using namespace kp;

namespace {

constexpr double kG = 9.81;
constexpr double kPiD = 3.14159265358979323846;

double tangent(double degrees) {
    const SinCos turn = sinCos(Real(degrees * kPiD / 180));
    return double(turn.sin) / double(turn.cos);
}

BodyId add(World& world, Body body, double friction) {
    body.friction = Real(friction);
    return world.addBody(body);
}

World withFloor(double friction) {
    World world;
    add(world, Body::box({5, 0.5, 5}, 0, {0, -0.5, 0}), friction);
    return world;
}

// Прямая призма: выпуклый многоугольник в плоскости xy, вытянутый на ±depth вдоль z.
Body prism(const std::vector<std::pair<double, double>>& outline, double depth, double density) {
    std::vector<Vector3> points;
    for (const auto& [x, y] : outline)
        for (double z : {-depth, depth}) points.push_back({Real(x), Real(y), Real(z)});
    return Body::hull(points, Real(density));
}

double farthest(const World& start, const World& now) {
    double most = 0;
    for (size_t i = 0; i < now.bodies().size(); ++i) {
        const Vector3 moved = now.bodies()[i].position - start.bodies()[i].position;
        most = std::max(most, double(moved.length()));
    }
    return most;
}

// --- Свес: восемь одинаковых досок на краю стола ---------------------------------------------------
// k-я сверху выступает над нижней на L / 2k: центр масс всех досок над любым краем опоры лежит ровно над этим краем
// (гармонический ряд). При выступах L / (2k · share) запас у каждого края один — (1 − 1 / share) L / 2.
World overhang(double share) {
    World world;
    const double length = 0.4, thickness = 0.04;
    add(world, Body::box({0.5, 0.5, 0.5}, 0, {-0.5, 0.5, 0}), 0.5);
    double edge = 0, height = 1 + thickness / 2;
    for (int k = 8; k > 0; --k, height += thickness) {
        edge += length / (2 * k * share);
        const Vector3 centre{Real(edge - length / 2), Real(height), 0};
        add(world, Body::box({Real(length / 2), Real(thickness / 2), 0.1}, 600, centre), 0.5);
    }
    return world;
}

// --- Лестница у стены: трение одно и то же на полу и на стене ---------------------------------------
// Тонкая лестница под углом φ стоит при μ >= (1 − sin φ) / cos φ; у толстой центр масс дальше от стены, и предел чуть
// ниже.
constexpr double kLadderFriction = 0.2586879286557817; // φ = 60°, толщина 0,02 длины
World ladder(double share) {
    const double mu = share * kLadderFriction, length = 2, thickness = 0.04;
    World world = withFloor(mu);
    add(world, Body::box({0.5, 2, 5}, 0, {-0.5, 2, 0}), mu);
    const SinCos lean = sinCos(kPi / 3);
    const Real half = Real(length / 2), rise = Real(thickness / 2);
    const Vector3 centre{half * lean.cos + rise * lean.sin, half * lean.sin + rise * lean.cos, 0};
    Body rungs = Body::box({half, rise, 0.25}, 600, centre);
    rungs.orientation = Quaternion::fromRotationVector({0, 0, 2 * kPi / 3});
    add(world, rungs, mu);
    return world;
}

// --- Карты: домик в levels этажей ---------------------------------------------------------------------
// Карта наклонена на 25° от отвеса, подошва стёсана по полу, верх — отвесно, по плоскости касания пары, и плоско, под
// перекрытие; ступни соседних пар разведены, перекрытие на этаж одно. Поэтому ребро ни с чем не встречается на ребро,
// нормали всех касаний однозначны, и предел трения — задача линейного программирования. Образец — домик из 26 карт у
// Kaufman и др. (2008) и Song и др. (2026).
constexpr double kCardHeight = 0.2, kCardFoot = 0.011, kCardTop = 0.003, kCardSheet = 0.01, kCardGap = 0.03;
World cardHouse(int levels, double friction) {
    World world = withFloor(friction);
    const double slope = tangent(25), run = kCardHeight * slope + kCardTop, pitch = 2 * run + kCardGap;
    for (int level = 0; level < levels; ++level) {
        const int pairs = levels - level;
        const double base = level * (kCardHeight + kCardSheet), half = pitch * (pairs - 1) / 2;
        for (int pair = 0; pair < pairs; ++pair)
            for (double side : {-1.0, 1.0}) {
                std::vector<std::pair<double, double>> card{{-run, 0},
                                                            {kCardFoot - run, 0},
                                                            {0, kCardHeight - (kCardFoot - kCardTop) / slope},
                                                            {0, kCardHeight},
                                                            {-kCardTop, kCardHeight}};
                for (auto& [x, y] : card) x = pitch * pair - half - side * x, y += base;
                add(world, prism(card, 0.075, 700), friction);
            }
        if (pairs > 1) {
            const Vector3 centre{0, Real(base + kCardHeight + kCardSheet / 2), 0};
            add(world, Body::box({Real(half + 0.01), Real(kCardSheet / 2), 0.075}, 700, centre), friction);
        }
    }
    return world;
}
constexpr double kCardsFriction = 0.19811608512797108, kHouseFriction = 0.3470586974867089; // пределы равновесия
World cards(double share) { return cardHouse(1, share * kCardsFriction); }
World house(double share) { return cardHouse(4, share * kHouseFriction); }

// --- Арка: полукруг среднего радиуса 1 м из 25 клиньев, трение 0,8 --------------------------------------
// Держится, пока линия давления помещается в толщину: сплошной арке нужно 0,1075 радиуса (Milankovitch 1907, Heyman
// 1967).
constexpr double kArchThickness = 0.10695878263406877;
World arch(double share) {
    World world = withFloor(0.8);
    const int stones = 25;
    const double thickness = share * kArchThickness;
    for (int k = 0; k < stones; ++k) {
        std::vector<std::pair<double, double>> stone;
        for (int end : {k, k + 1})
            for (double radius : {1 - thickness / 2, 1 + thickness / 2}) {
                const SinCos turn = sinCos(Real(kPiD * end / stones));
                stone.emplace_back(radius * double(turn.cos), radius * double(turn.sin));
            }
        add(world, prism(stone, 0.15, 2000), 0.8);
    }
    return world;
}

// --- Куб на вращающемся столе: трение удерживает его на окружности, пока μ g >= Ω² r ---------------------
constexpr double kTableSpeed = 3, kSeat = 0.5;
World passenger(double share) {
    World world;
    const double friction = share * kTableSpeed * kTableSpeed * kSeat / kG;
    Body table = Body::box({3, 0.25, 3}, 0, {0, -0.25, 0});
    table.drivenSpin = {0, Real(kTableSpeed), 0};
    add(world, table, friction);
    Body cube = Body::box({0.05, 0.05, 0.05}, 1000, {Real(kSeat), 0.05, 0});
    cube.linearMomentum = (1 / cube.mass.inverseMass) * Vector3{0, 0, Real(-kTableSpeed * kSeat)};
    cube.angularMomentum = {0, Real(kTableSpeed) / cube.mass.inverseInertia.y, 0};
    add(world, cube, friction);
    return world;
}
double drifted(const World&, const World& now) {
    const Vector3 at = now.bodies()[1].position;
    return std::abs(std::sqrt(double(at.x * at.x + at.z * at.z)) - kSeat);
}

} // namespace

const std::vector<HardScene>& hardScenes() {
    static const std::vector<HardScene> all = {
        {"overhang", "свес: восемь досок на краю стола", overhang, 10, farthest, 0.02, {0.1, 1.1, 0}, 2},
        {"ladder", "лестница у стены", ladder, 10, farthest, 0.02, {0.5, 0.8, 0}, 4},
        {"cards", "две карты шалашиком", cards, 10, farthest, 0.01, {0, 0.1, 0}, 0.7},
        {"card-house", "карточный домик в четыре этажа", house, 10, farthest, 0.01, {0, 0.4, 0}, 1.8},
        {"thin-arch", "арка из 25 камней на пределе толщины", arch, 10, farthest, 0.02, {0, 0.5, 0}, 3.5},
        {"turntable", "куб на вращающемся столе", passenger, 10, drifted, 0.01, {0, 0, 0}, 1.4},
    };
    return all;
}
