// Поиск касаний основного шага: дерево против полного перебора, площадки двух оболочек, круглые тела формулами против
// независимого расчёта GJK, рельеф из треугольников, проверка пути быстрых тел.
#include "Check.hpp"
#include "TestWorld.hpp"
#include "body/BodyState.hpp"
#include "collision/contact_patch/FacetPatch.hpp"
#include "collision/narrowphase/SolidCylinder.hpp"

#include "body/CompoundBodyBuilder.hpp"
#include "collision/shapes/Facet.hpp"
#include "collision/narrowphase/EntryKey.hpp"
#include "collision/ContactPair.hpp"
#include "collision/PairFinder.hpp"
#include "collision/narrowphase/WideHullAxes.hpp"
#include "collision/narrowphase/ClosestPoints.hpp"
#include "collision/narrowphase/HullClip.hpp"
#include "collision/shapes/ConvexDecomposition.hpp"
#include "collision/shapes/Sphere.hpp"
#include "collision/ContactSearch.hpp"
#include "threads/WorkerPool.hpp"
#include "world/World.hpp"

#include <algorithm>
#include <cmath>
#include <random>

namespace {
using namespace kp;
using namespace kp::test;

// Поиск касаний с памятью прошлого кадра, как его ведёт шаг.
struct Search {
    using Key = EntryKey;
    ContactSearch geometry;
    ContactSearch::FrameContacts now, last;

    void collect(const std::vector<Body>& bodies) {
        std::swap(now, last);
        ContactSearch::BodyStates states(bodies.size());
        for (size_t i = 0; i < bodies.size(); ++i)
            states[i].linearVelocity = toFloat(bodies[i].linearVelocity()),
            states[i].angularVelocity = toFloat(bodies[i].angularVelocity()), states[i].deltaRotation.scalarPart = 1;
        geometry.findContacts(bodies, states, {}, {kOnBoundary, kFrame}, last, now);
    }
    std::vector<Key> keys() const {
        std::vector<Key> all;
        for (const Contact& contact : now.contacts)
            all.push_back({contact.key[0], contact.key[1], contact.key[2], contact.key[3]});
        return all;
    }
    // Доля кадра до удара: тело body проходит delta, м, и поворот turn; прочие стоят или идут, как сказано в moves (по
    // телам).
    Real sweep(const std::vector<Body>& bodies, int body, Vector3 delta, Quaternion turn,
               const std::vector<ContactSearch::BodyMove>& moves = {}) {
        collect(bodies);
        StepArray<ContactSearch::Obstacle> kind(bodies.size());
        for (size_t i = 0; i < bodies.size(); ++i)
            kind[i] = int(i) == body ? ContactSearch::Obstacle::None
                                     : geometry.obstacle(int(i), moves.empty() ? Vector3{} : moves[i].delta);
        const std::vector<int> first(bodies.size() + 1, 0); // касаний в обход поиска нет
        const std::vector<ContactEdge> none(1);
        const StepArray<unsigned char> branches = geometry.obstacleBranches(kind.data());
        return geometry.sweepFraction(body, delta, turn,
                                      {kind.data(), none.data(), first.data(), branches.data(), moves.data()});
    }
};

// Соседи — ровно те пары, чьи раздутые рамки пересекаются (полный перебор), и ни одна пара в досягаемости не потеряна.
// Тела сдвигаются понемногу и не все; каждое восьмое без массы.
void neighboursMatchOracle() {
    const Real reach = kSpeculativeDistance + kContactDistance;
    std::vector<Body> bodies;
    std::vector<ShapeTree::PartOwner> owners;
    std::vector<int> first;
    for (int i = 0; i < 513; ++i) {
        bodies.push_back(
            Body::box({0.1, 0.1, 0.1}, i % 8 ? 1000 : 0, 0.27 * Vector3{Real(i % 9), Real(i / 9 % 8), Real(i / 72)}));
        owners.emplace_back(i, 0), first.push_back(i);
    }
    first.push_back(513);
    ShapeTree tree;
    Neighbours neighbours;
    tree.reset(bodies, owners);
    std::mt19937 dice(63);
    for (int frame = 0; frame < 32; ++frame) {
        for (int i = 0; i < 513; ++i) {
            if (frame && dice() % 7 < 3) bodies[size_t(i)].position.x += dice() % 2 ? 0.053 : -0.053;
            tree.update(i, bodies[size_t(i)], {});
        }
        neighbours.update(tree, {owners, first, false}, nullptr);
        std::vector<ShapeTree::PartOwner> found, expected;
        for (const Neighbours::Range& range : neighbours.ranges(64))
            for (const Neighbours::Pair* pair = range.begin; pair != range.end; ++pair)
                found.emplace_back(pair->partA, pair->partB);
        int lost = 0;
        for (int i = 0; i < 513; ++i)
            for (int j = i + 1; j < 513; ++j) {
                const Body &a = bodies[size_t(i)], &b = bodies[size_t(j)];
                if (a.hasInfiniteMass() && b.hasInfiniteMass()) continue;
                if (overlapping(tree.bounds(i), tree.bounds(j))) expected.emplace_back(i, j);
                if (overlapping(shapeBounds(a, reach), shapeBounds(b, reach)))
                    lost += !std::binary_search(found.begin(), found.end(), ShapeTree::PartOwner{i, j});
            }
        found.erase(std::remove_if(found.begin(), found.end(),
                                   [&](ShapeTree::PartOwner p) {
                                       return bodies[size_t(p.first)].hasInfiniteMass() &&
                                              bodies[size_t(p.second)].hasInfiniteMass();
                                   }),
                    found.end());
        CHECK(std::is_sorted(found.begin(), found.end()) && found == expected, "кадр %d: соседей %d, перебором %d",
              frame, int(found.size()), int(expected.size()));
        CHECK(!lost, "кадр %d: потеряно пар в досягаемости: %d", frame, lost);
        tree.rebuild();
    }
}

// Найденные пары списка соседей по возрастанию.
std::vector<ShapeTree::PartOwner> pairsOf(Neighbours& neighbours) {
    std::vector<ShapeTree::PartOwner> found;
    for (const Neighbours::Range& range : neighbours.ranges(64))
        for (const Neighbours::Pair* pair = range.begin; pair != range.end; ++pair)
            found.emplace_back(pair->partA, pair->partB);
    return found;
}

// Отрезок d + t s, 0 ≤ t ≤ 1, входит в ящик с полуразмером half вокруг нуля (метод плит).
bool segmentMeetsBox(Vector3 d, Vector3 s, Real half) {
    const Real from[3] = {d.x, d.y, d.z}, along[3] = {s.x, s.y, s.z};
    Real in = 0, out = 1;
    for (int k = 0; k < 3; ++k) {
        if (along[k] == 0) {
            if (std::abs(from[k]) > half) return false;
            continue;
        }
        const Real a = (-half - from[k]) / along[k], b = (half - from[k]) / along[k];
        in = std::max(in, std::min(a, b)), out = std::min(out, std::max(a, b));
    }
    return in <= out;
}

// Быстрая часть (рамка раздута на путь за кадр) встречает другую быструю часть по всему пути, а медленную — как и
// прежде, по рамке без пути. Два дерева над одними телами: у одного быстрым частям задан рост рамки на путь, у другого
// нет. Пара с одной быстрой частью в обоих деревьях одна и та же; пара, где обе части быстрые и их прямые пути за кадр
// сводят кубы ближе досягаемости, найдена, как бы далеко они ни были в начале.
void fastPartsMeet() {
    constexpr int kBodies = 160;
    const Real reach = kSpeculativeDistance + kContactDistance;
    std::vector<Body> bodies;
    std::vector<ShapeTree::PartOwner> owners;
    std::vector<int> first;
    for (int i = 0; i < kBodies; ++i) {
        bodies.push_back(Body::box({0.1, 0.1, 0.1}, 1000, 0.43 * Vector3{Real(i % 6), Real(i / 6 % 6), Real(i / 36)}));
        owners.emplace_back(i, 0), first.push_back(i);
    }
    first.push_back(kBodies);
    std::vector<Vector3> shift(kBodies);
    ShapeTree swept, plain;
    Neighbours sweptNeighbours, plainNeighbours;
    swept.reset(bodies, owners), plain.reset(bodies, owners);
    std::mt19937 dice(64);
    const auto unit = [&] { return Real(dice() % 2001) / 1000 - 1; };
    for (int frame = 0; frame < 24; ++frame) {
        for (int i = 0; i < kBodies; ++i) {
            const bool isFast = dice() % 3 == 0;
            shift[size_t(i)] = isFast ? 0.7 * Vector3{unit(), unit(), unit()} : Vector3{};
            // Каждое тело уходит на 5 см — дальше запаса рамки, и оба дерева измеряют его заново.
            const Vector3 axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
            bodies[size_t(i)].position += Real(dice() % 2 ? 0.05 : -0.05) * axes[dice() % 3];
            plain.update(i, bodies[size_t(i)], {});
            swept.update(i, bodies[size_t(i)],
                         {std::abs(shift[size_t(i)].x), std::abs(shift[size_t(i)].y), std::abs(shift[size_t(i)].z)});
        }
        sweptNeighbours.update(swept, {owners, first, false}, nullptr),
            plainNeighbours.update(plain, {owners, first, false}, nullptr);
        const auto found = pairsOf(sweptNeighbours), before = pairsOf(plainNeighbours);
        int lost = 0, spurious = 0;
        for (int i = 0; i < kBodies; ++i)
            for (int j = i + 1; j < kBodies; ++j) {
                const bool wasFound = std::binary_search(before.begin(), before.end(), ShapeTree::PartOwner{i, j});
                const bool isFound = std::binary_search(found.begin(), found.end(), ShapeTree::PartOwner{i, j});
                const bool isFastPair = shift[size_t(i)].lengthSquare() > 0 && shift[size_t(j)].lengthSquare() > 0;
                lost += wasFound && !isFound;
                spurious += !isFastPair && isFound != wasFound;
                if (!isFastPair) continue;

                // Относительный путь второго куба — отрезок d + t s; у куба первого с досягаемостью границы — ящик с
                // полуразмером 0,2 + reach.
                lost += segmentMeetsBox(bodies[size_t(j)].position - bodies[size_t(i)].position,
                                        shift[size_t(j)] - shift[size_t(i)], 0.2 + reach) &&
                        !isFound;
            }
        CHECK(!lost, "кадр %d: потеряно пар у быстрых частей: %d", frame, lost);
        CHECK(!spurious, "кадр %d: пар с одной быстрой частью найдено иначе, чем без пути: %d", frame, spurious);
        swept.rebuild(), plain.rebuild();
    }
}

// Касания составного тела с несколькими: порядок (A, B, p, q) не совпадает с порядком листьев (A, p, B, q). Меняются
// форма и число тел.
void partOrder() {
    const auto twoSpheres = [](Real x) {
        return CompoundBodyBuilder::compound(
            {Body::sphere(0.1, 500, {x, -0.11, 0}), Body::sphere(0.1, 500, {x, 0.11, 0})});
    };
    std::vector<Body> bodies{twoSpheres(0), twoSpheres(0.15), twoSpheres(-0.15)};
    Search search;
    for (int i = 0; i < 3; ++i) {
        search.collect(bodies);
        const auto keys = search.keys();
        CHECK(std::is_sorted(keys.begin(), keys.end()), "порядок касаний на шаге %d", i);
        CHECK(std::adjacent_find(keys.begin(), keys.end()) == keys.end(), "повтор касания на шаге %d", i);
        if (i == 0) CHECK(keys.size() >= 4, "должны встретиться части обоих соседей");
        if (i == 0) bodies[2] = Body::sphere(0.13, 400, {-0.15, 0, 0});
        else bodies.pop_back();
    }
}

// Касания из дерева — те же, что у полного перебора частей: тело поворачивается, фильтр включается и выключается, форма
// растёт и меняется.
void contactsMatchAllPairs() {
    const Body part = Body::box({0.09, 0.12, 0.15}, 750, {0.32, 0.07, 0});
    std::vector<Body> bodies{CompoundBodyBuilder::compound({part, Body::sphere(0.11, 750, {-0.22, 0, 0})}),
                             Body::box({0.18, 0.12, 0.15}, 0, {0.58, 0, 0}), Body::sphere(0.08, 500, {-0.41, 0, 0})};
    const auto round = std::make_shared<Sphere>(0.08);
    bodies[2].shape = round;
    Search search;
    for (int frame = 0; frame < 20; ++frame) {
        bodies[0].orientation = Quaternion::fromRotationVector({0, 0.035 * frame, 0.015 * frame}),
        bodies[0].position.z = -0.008 * frame;
        bodies[0].filter.group = frame >= 5 && frame < 10 ? 1 : 0, bodies[2].filter.group = 1;
        if (frame == 13) round->radius = 0.28;
        if (frame == 16) bodies[1] = Body::sphere(0.19, 600, {0.36, 0.03, -0.15});
        search.collect(bodies);
        std::vector<EntryKey> expected;
        for (int a = 0; a < int(bodies.size()); ++a)
            for (int b = a + 1; b < int(bodies.size()); ++b) {
                const Body &one = bodies[size_t(a)], &other = bodies[size_t(b)];
                if (!touches(one.filter, other.filter)) continue;
                for (int i = 0; i < one.partCount(); ++i)
                    for (int j = 0; j < other.partCount(); ++j)
                        if (examineIncidentPair(one.part(i), other.part(j), kSpeculativeDistance, kOnBoundary))
                            expected.push_back({a, b, i, j});
            }
        CHECK(search.keys() == expected, "дерево частей и полный перебор, кадр %d", frame);
    }
}

void wholeFace() {
    const Body floor = Body::box({2, 0.1, 2}, 0, {0, -0.1, 0});
    Body block = Body::box({0.2, 0.1, 0.15}, 1000, {0, 0.132, 0});
    block.orientation = Quaternion::fromRotationVector({0, 0, 0.15});
    const auto pair = examineIncidentPair(floor, block, 0.02, kOnBoundary);
    CHECK(pair && pair->manifold.count == 4, "четыре вершины наклонной грани");
    if (!pair) return;
    Real low = 1, high = -1;
    for (const ContactPoint& point : pair->manifold.points)
        low = std::min(low, point.separation), high = std::max(high, point.separation);
    CHECK(low < 0.02 && high > 0.04, "часть грани внутри полосы, зазоры %.9g и %.9g м", double(low), double(high));
}

// Две параллельные грани: зазор тот же в обоих порядках тел, а за полосой касания нет.
void speculativeBand() {
    const Body a = Body::box({0.1, 0.1, 0.1}, 1000, {});
    for (const Real gap : {-0.009, -0.005, 0.0, 0.01999, 0.02001, 0.02009, 0.02011}) {
        const Body b = Body::box({0.1, 0.1, 0.1}, 1000, {0.2 + gap, 0, 0});
        for (const bool swap : {false, true}) {
            Real far = 0;
            const auto pair = examineIncidentPair(swap ? b : a, swap ? a : b, 0.02, kOnBoundary, &far);
            if (gap > 0.02 + kContactDistance) {
                CHECK(!pair && far > 0.02 + kContactDistance, "зазор %.8g м за полосой", gap);
                continue;
            }
            CHECK(pair && pair->manifold.count == 4, "зазор %.8g м, ожидалось четыре точки", gap);
            if (!pair) continue;
            CHECK_NEAR(pair->manifold.normal.x, swap ? -1 : 1, 1e-12);
            for (const ContactPoint& point : pair->manifold.points) {
                CHECK_NEAR(point.separation, gap, 1e-12);
                CHECK_NEAR((point.onB - point.onA).dot(pair->manifold.normal), gap, 1e-12);
            }
        }
    }
}

// Память оси прошлого кадра ускоряет поиск, но не решает: новая ось берёт верх, и негодная запись не вредит.
void cachedAxis() {
    const Body a = Body::box({0.1, 0.1, 0.1}, 780, {});
    Body b = Body::box({0.1, 0.1, 0.1}, 780, {0.199, 0, 0});
    SeparatingAxisCache cache;
    const auto next = [&] { return examineIncidentPair(a, b, 0.02, kOnBoundary, nullptr, {&cache}); };
    const auto initial = next();
    CHECK(initial && initial->manifold.count == 4 && cache.featureA >= 0, "первый контакт по x");
    b.position = {0, 0.199, 0};
    const auto turned = next();
    CHECK(turned && turned->manifold.count == 4 && turned->manifold.normal.y > 0.999, "старая ось уступает новой по y");
    b.position.y = 0.221;
    CHECK(!next(), "свежие опоры за границей");
    b.position = {0, 0, 0.195}, cache = {SeparatingAxisCache::Kind::EdgePair, 999, 999};
    const auto changed = next();
    CHECK(changed && changed->manifold.normal.z > 0.999, "смена списка рёбер");
}

void finiteFeatures() {
    const Body a = Body::box({0.1, 0.1, 0.1}, 1000, {});
    Body b = Body::box({0.1, 0.1, 0.1}, 1000, {0.205, 0.206, 0});
    const auto count = [&] {
        const auto pair = examineIncidentPair(a, b, 0.02, kOnBoundary);
        return pair ? pair->manifold.count : 0;
    };
    CHECK(count() == 0, "пустые многоугольники в полосе дали контакт");
    b.position.x = 0.18;
    CHECK(count() == 4, "перекрывающиеся грани с зазором 6 мм");
    Vector3 onA, onB;
    const auto edges = [&](Real x, Real y) {
        return clip::closestWithinEdges({}, {1, 0, 0}, {x, y, 0.006}, {0, 1, 0}, onA, onB);
    };
    CHECK(edges(0.4, -0.7) && (onA - Vector3{0.4, 0, 0}).length() < 1e-12 &&
              (onB - Vector3{0.4, 0, 0.006}).length() < 1e-12,
          "общая нормаль конечных рёбер");
    CHECK(edges(1, -1), "контакт концов рёбер");
    CHECK(!edges(1.001, -0.7) && !edges(0.4, 0.001), "проекция за одним из концов");
    CHECK(!clip::closestWithinEdges({}, {1, 0, 0}, {0, 0, 0.006}, {-1, 0, 0}, onA, onB), "параллельные рёбра");
}

// Гантель поворачивается над плитой: шар проходит через неё, хотя в начале и в конце пути плиты не касается ни один.
void rotatingSweep() {
    std::vector<Body> bodies{Body::box({2, 0.02, 2}, 0, {}),
                             CompoundBodyBuilder::compound({Body::sphere(0.08, 1000, {-0.6, 0.36, 0}),
                                                            Body::sphere(0.08, 1000, {0.6, 0.36, 0})})};
    Search search;
    const Real part = search.sweep(bodies, 1, {}, Quaternion::fromRotationVector({0, 0, 1.4}));
    CHECK(part > 0.2 && part < 0.5, "время удара вращающейся смещённой части %.6f", double(part));
    const Quaternion half{0, 0, 0, 1};
    const Real hit = search.sweep(bodies, 1, {}, half);
    CHECK(hit > 0 && hit < 0.5, "удар на дуге между концами хорды %.6f", double(hit));
    bodies.push_back(Body::box({0.1, 0.1, 0.1}, 0, {50, 50, 50}));
    CHECK(search.sweep(bodies, 1, {}, half) == hit, "далёкая вторая опора доли не меняет");
    bodies.pop_back();
    bodies[0].position.y = -1;
    CHECK(search.sweep(bodies, 1, {}, half) == 1, "свободный поворот выше опоры");
    bodies[0].position = {5, 0, 0};
    CHECK(search.sweep(bodies, 1, {}, half) == 1, "свободный поворот сбоку от опоры");
    bodies[0].position = {}, bodies[0].filter.group = bodies[1].filter.group = 1;
    CHECK(search.sweep(bodies, 1, {}, half) == 1, "отключённая пара");
    bodies[1].filter.group = 0, bodies[0].drivenVelocity.x = 1;
    CHECK(search.sweep(bodies, 1, {}, half) == 1, "опора, которую двигают, пути не режет: её ведёт решатель");
}

// Случайные тела с постоянным зерном.
struct Dice {
    std::mt19937_64 engine{12345};
    Real between(Real low, Real high) { return low + (high - low) * Real(engine() >> 11) / Real(9007199254740992.0); }
    Vector3 inCube(Real half) { return {between(-half, half), between(-half, half), between(-half, half)}; }
    Quaternion turn() { return Quaternion::fromRotationVector(inCube(3)); }
    bool coin() { return engine() % 2; }
};

PlacedPart placed(const Body& body) {
    PlacedPart part;
    const Transform pose = body.shapePose();
    part.centre = pose.position, part.boundingRadius = body.boundingRadius(), part.arm = pose.position - body.position;
    for (int k = 0; k < 3; ++k) part.axes[k] = pose.direction({Real(k == 0), Real(k == 1), Real(k == 2)});
    if (const ConvexHull* hull = body.shape->hull(); hull && hull->boxHalf()) part.halfExtents = *hull->boxHalf();
    return part;
}

PartCore coreOf(const Body& body) {
    const ShapeData data = body.shape->data();
    const ConvexHull* hull = body.shape->hull();
    return {hull, hull ? hull->facet.get() : nullptr, data.halfLength, data.coreRadius, data.radius};
}

enum class Kind { box, hull, sphere, capsule, cylinder };
const char* const kNames[] = {"брусок", "оболочка", "шар", "капсула", "цилиндр"};

Body anyOf(Kind kind, Dice& dice) {
    switch (kind) {
    case Kind::box: return Body::box({dice.between(0.05, 0.4), dice.between(0.05, 0.4), dice.between(0.05, 0.4)}, 1000);
    case Kind::sphere: return Body::sphere(dice.between(0.03, 0.2), 1000);
    case Kind::capsule: return Body::capsule(dice.between(0.05, 0.3), dice.between(0.03, 0.15), 1000);
    case Kind::cylinder: return Body::cylinder(dice.between(0.05, 0.3), dice.between(0.03, 0.2), 1000);
    case Kind::hull: break;
    }
    std::vector<Vector3> points;
    for (int i = 0; i < 12; ++i) points.push_back(dice.inCube(0.2));
    return Body::hull(points, 1000);
}

// Быстрое тело останавливают и другие быстрые: путь пары меряется по относительному сдвигу. Два куба с полуразмером 0,1
// м в метре друг от друга, зазор 0,8 м, остановка на зазоре kLinearSlop = 5 мм: идут навстречу по 0,6 м — доля (0,8 −
// 0,005) / 1,2 = 0,6625; едут вместе — доли нет; встречный стоит — доли тоже нет, 0,6 < 0,8. Скорость тел задана и в
// самих телах: по ней дерево раздувает рамку быстрого куба на его путь, и встречный куб попадает в запрос.
void fastObstacle() {
    const Quaternion straight{1, 0, 0, 0};
    const Vector3 ahead{0.6, 0, 0};
    const auto cubes = [&](Vector3 pathA, Vector3 pathB) {
        std::vector<Body> bodies{Body::box({0.1, 0.1, 0.1}, 1000, {}), Body::box({0.1, 0.1, 0.1}, 1000, {1, 0, 0})};
        bodies[0].linearMomentum = (1 / (kFrame * bodies[0].mass.inverseMass)) * pathA;
        bodies[1].linearMomentum = (1 / (kFrame * bodies[1].mass.inverseMass)) * pathB;
        return bodies;
    };
    Search search;
    CHECK_NEAR(search.sweep(cubes(ahead, -ahead), 0, ahead, straight, {{}, {-ahead, 0}}), 0.6625, 0.005);
    CHECK(search.sweep(cubes(ahead, {}), 0, ahead, straight) == 1, "встречное тело стоит: до него 0,6 м не хватает");
    CHECK(search.sweep(cubes(ahead, ahead), 0, ahead, straight, {{}, {ahead, 0}}) == 1,
          "оба едут вместе: друг друга не останавливают");
    CHECK(search.sweep(cubes(ahead, {-0.6, 0.5, 0}), 0, ahead, straight, {{}, {Vector3{-0.6, 0.5, 0}, 0}}) == 1,
          "встречное тело проходит мимо: на 0,5 м в стороне");
}

// Подвинуть body к ground вдоль way до зазора gap, м (отрицательный — на столько вошли скругления).
void bringClose(const Body& ground, Body& body, Vector3 way, Real gap) {
    body.position = ground.position + (2 / way.length()) * way;
    for (int k = 0; k < 12; ++k) {
        const ClosestPoints now = closestPoints(*ground.shape, ground.shapePose(), *body.shape, body.shapePose());
        if (now.coresOverlap) return;
        body.position = body.position - (Real(0.9) * (now.distance - gap) / way.length()) * way;
    }
}

// Круглое тело у бруска, оболочки и круглых: расстояние формул — расстояние GJK с нуля. Мера и для вошедших — зазор
// опорных плоскостей вдоль найденной оси: у верной оси он наибольший. Дальше kNear ось не сверяется: такая площадка не
// давит, а у торца над краем грани нормаль — грани, не края. Где формулы не берутся (unknown), решает общий поиск.
void roundsMatchGjk(Kind other, Kind round, Real tolerance) {
    constexpr Real kNear = 0.005; // м
    Dice dice;
    int touching = 0, wrong = 0;
    double worst = 0;
    for (int i = 0; i < 1500; ++i) {
        Body ground = anyOf(other, dice), body = anyOf(round, dice);
        ground.position = dice.inCube(1), ground.orientation = dice.turn(), body.orientation = dice.turn();
        bringClose(ground, body, dice.inCube(1), dice.between(-0.01, 0.03));
        const ClosestPoints truth = closestPoints(*ground.shape, ground.shapePose(), *body.shape, body.shapePose());
        if (truth.coresOverlap) continue;
        const bool swap = dice.coin();
        const Body &a = swap ? body : ground, &b = swap ? ground : body;
        Contact contact{};
        SimplexCache simplex{};
        const Real margin = kSpeculativeDistance + kContactDistance;
        Real far = 0;
        const TouchResult met = collideRound({placed(a), coreOf(a)}, {placed(b), coreOf(b)}, {margin, nullptr, far},
                                             nullptr, simplex, contact);
        if (met == TouchResult::Unknown) continue;
        if (met ==
            TouchResult::Apart) { // запомненный зазор — не больше настоящего: до его исчерпания пара не проверяется
            wrong += truth.distance < margin - 1e-6 || far > truth.distance + 1e-6;
            continue;
        }
        ++touching;
        Real least = 1;
        for (size_t k = 0; k < contact.pointCount; ++k) least = std::min(least, Real(contact.points[k].separation));
        const Vector3 normal = (1 / toReal(contact.normal).length()) * toReal(contact.normal);
        const double loss = truth.distance > kNear
                                ? 0
                                : double(gapAlong(a, b, swap ? -truth.normal : truth.normal) - gapAlong(a, b, normal));
        const double gap = std::fabs(double(least - gapAlong(a, b, normal)));
        wrong += contact.pointCount == 0 || truth.distance > margin + 1e-6;
        worst = std::max({worst, loss, truth.distance <= 0 ? gap : std::fabs(double(least - truth.distance))});
    }
    CHECK(wrong == 0, "%s–%s: неверных ответов %d", kNames[int(other)], kNames[int(round)], wrong);
    CHECK(touching > 200, "%s–%s: касаний всего %d", kNames[int(other)], kNames[int(round)], touching);
    CHECK(worst < double(tolerance), "%s–%s: ошибка зазора или оси %.3g мм", kNames[int(other)], kNames[int(round)],
          1e3 * worst);
}

// Место отрезка, ближайшее к цилиндру, — не дальше найденного делением на три. Отрезки — любые, вдоль оси, почти вдоль
// и поперёк.
void segmentNearCylinder() {
    Dice dice;
    double worst = 0;
    for (int i = 0; i < 20000; ++i) {
        const Vector3 way = dice.inCube(1), axis = (1 / way.length()) * way, at = dice.inCube(i % 2 ? 0.2 : 0.8);
        const SolidCylinder solid{dice.inCube(0.1), axis, dice.between(0.05, 0.3), dice.between(0.03, 0.2)};
        Vector3 along = dice.inCube(0.18);
        if (i % 5 == 0) along = Real(0.15) * axis + (i % 3 ? Real(1e-9) : Real(0)) * way;
        if (i % 5 == 1) along = along - axis.dot(along) * axis;
        const auto distance = [&](Real t) {
            const Vector3 p = at + t * along;
            return (p - solid.closestPoint(p)).length();
        };
        Real low = -1, high = 1;
        for (int k = 0; k < 120; ++k) {
            const Real a = low + (high - low) / 3, b = high - (high - low) / 3;
            if (distance(a) <= distance(b)) high = b;
            else low = a;
        }
        const Real t = solid.closestParameter(at, along);
        CHECK(t >= -1 && t <= 1, "место %.17g — вне отрезка", double(t));
        worst = std::max(worst, double(distance(t) - distance((low + high) / 2)));
    }
    CHECK(worst < 1e-12, "отрезок и цилиндр: найденное место дальше ближайшего на %.3g м", worst);
}

// Многогранник над одним треугольником рельефа. Самая низкая его вершина над треугольником и ближе полосы — касание
// обязано быть, и наименьший зазор — её высота. Точки лежат над треугольником, на поверхности тела, не дальше четырёх.
void facetTakesLowest(Kind kind) {
    Dice dice;
    int tried = 0, wrong = 0;
    double off = 0;
    for (int i = 0; i < 4000; ++i) {
        TriangleMesh mesh;
        mesh.vertices = {{-0.4, dice.between(-0.1, 0.1), -0.3},
                         {-0.2, dice.between(-0.1, 0.1), 0.4},
                         {0.4, dice.between(-0.1, 0.1), dice.between(-0.2, 0.2)}},
        mesh.triangles = {{0, 1, 2}};
        const Body terrain = CompoundBodyBuilder::ground(mesh, Real(0.3)), prism = terrain.part(0);
        const Facet& facet = *prism.shape->hull()->facet;
        Body body = anyOf(kind, dice);
        body.orientation = dice.turn(), body.position = {dice.between(-0.2, 0.2), 0, dice.between(-0.2, 0.2)};
        const auto over = [&](Vector3 at, int plane) { // место мира над плоскостью призмы
            const Vector3 p = prism.shapePose().localPoint(at);
            return p.x * facet.normal.x[plane] + p.y * facet.normal.y[plane] + p.z * facet.normal.z[plane] -
                   facet.offset[plane];
        };
        const std::vector<Vector3>& vertices = body.shape->hull()->vertices();
        const auto height = [&](Vector3 vertex) { return over(body.shapePose().point(vertex), 0); };
        const auto lowest = [&] {
            return *std::min_element(vertices.begin(), vertices.end(),
                                     [&](Vector3 p, Vector3 q) { return height(p) < height(q); });
        };
        const Vector3 up = prism.shapePose().direction(facet.face.normal);
        body.position = body.position + (dice.between(-0.02, 0.019) - height(lowest())) * up;
        const Vector3 low = body.shapePose().point(lowest());
        const bool inside = std::max({over(low, 1), over(low, 2), over(low, 3)}) < -1e-4, swap = dice.coin();
        Contact contact{};
        SimplexCache simplex{};
        Real far = 0;
        const Within within{kSpeculativeDistance + kContactDistance, nullptr, far};
        const Body &a = swap ? body : prism, &b = swap ? prism : body;
        const TouchResult met = collideOnFacet({placed(a), coreOf(a)}, {placed(b), coreOf(b)}, within, kOnBoundary,
                                               nullptr, simplex, contact);
        if (inside) ++tried, wrong += met != TouchResult::Touching;
        if (met != TouchResult::Touching) continue;
        Real least = 1;
        for (size_t k = 0; k < contact.pointCount; ++k) {
            const PointInput<float>& point = contact.points[k];
            const Vector3 up = (swap ? -1 : 1) * toReal(contact.normal),
                          at = a.position + toReal(point.armA) + Real(0.5) * point.separation * up;
            least = std::min(least, Real(point.separation)),
            off = std::max(off, std::fabs(double(over(at, 0) - point.separation)));
            wrong += std::max({over(at, 1), over(at, 2), over(at, 3)}) > kOnBoundary + 1e-6 || contact.pointCount > 4;
            Real outside = -1;
            for (const ConvexHull::Face& face : body.shape->hull()->faces())
                outside = std::max(outside, face.normal.dot(body.shapePose().localPoint(at)) - face.offset);
            off = std::max(off, std::fabs(double(outside)));
        }
        if (inside)
            off = std::max(off, contact.pointCount < 4 ? std::fabs(double(least - over(low, 0)))
                                                       : 0.0); // из многих точек берут четыре, и не всегда нижнюю
    }
    CHECK(tried > 1500 && wrong == 0, "%s над треугольником: неверных ответов %d из %d", kNames[int(kind)], wrong,
          tried);
    CHECK(off < 1e-6, "%s над треугольником: точка мимо поверхности или зазора на %.3g м", kNames[int(kind)], off);
}

// Сетка 5 × 5 клеток по 0,25 м со случайными высотами, сдвигами вершин до bump и диагоналями: есть и тупые углы.
TriangleMesh bumpy(Dice& dice, Real bump) {
    TriangleMesh ground;
    const int side = 6;
    for (int i = 0; i < side * side; ++i)
        ground.vertices.push_back(Vector3{(i % side - 2.5) * 0.25, 0, (i / side - 2.5) * 0.25} + dice.inCube(bump));
    for (int i = 0; i < side * side; ++i) {
        if (i % side == side - 1 || i / side == side - 1) continue;
        const int a = i, b = i + 1, c = i + side, d = c + 1;
        if (dice.coin()) ground.triangles.push_back({a, c, b}), ground.triangles.push_back({b, c, d});
        else ground.triangles.push_back({a, c, d}), ground.triangles.push_back({a, d, b});
    }
    return ground;
}

// Веер из четырёх треугольников вокруг одной вершины. Углы при ней — от 40° до 140°: за тупым телу ближе бывает
// соседняя сторона.
TriangleMesh fan(Dice& dice) {
    TriangleMesh ground{{{0, dice.between(0, 0.1), 0}}, {}};
    for (int k = 0; k < 4; ++k) {
        const Vector3 way = Quaternion::fromRotationVector({0, kPi / 2 * k + dice.between(-0.43, 0.43), 0})
                                .rotate({dice.between(0.2, 0.4), 0, 0});
        ground.vertices.push_back(way + Vector3{0, dice.between(-0.1, 0.1), 0}),
            ground.triangles.push_back({0, 1 + k, 1 + (k + 1) % 4});
    }
    return ground;
}

// Многогранник не над треугольником: весь за одной из его стен или выше полосы.
bool clearOf(const Body& prism, const Body& body, Real band) {
    const Facet& facet = *prism.shape->hull()->facet;
    const Transform pose = body.shapePose(), ground = prism.shapePose();
    for (int plane = 0; plane < 4; ++plane) {
        const Vector3 n{facet.normal.x[plane], facet.normal.y[plane], facet.normal.z[plane]};
        Real least = std::numeric_limits<Real>::infinity();
        for (const Vector3& p : body.shape->hull()->vertices())
            least = std::min(least, n.dot(ground.localPoint(pose.point(p))) - facet.offset[plane]);
        if (least > (plane ? Real(0) : band)) return true;
    }
    return false;
}

// Запас пары с треугольником рельефа: пока тело не прошло его сдвигом и поворотом вместе, касания с этим треугольником
// нет — и по расчёту без отсева: круглого тела — точному, многогранника — по стенам.
void facetSpareHolds(Kind kind) {
    constexpr Real kBand = kSpeculativeDistance + kContactDistance;
    Dice dice;
    int tried = 0, wrong = 0, close = 0;
    for (int i = 0; i < 2300; ++i) {
        const bool grid = i < 300;
        const Body terrain = CompoundBodyBuilder::ground(grid ? bumpy(dice, 0.08) : fan(dice), Real(0.3));
        Body body = anyOf(kind, dice);
        body.orientation = dice.coin() ? dice.turn()
                                       : Quaternion::fromRotationVector({Real(1.5708) + dice.between(-0.1, 0.1), 0, 0});
        const Real wide = grid ? 0.4 : 0.2;
        body.position = {dice.between(-wide, wide), dice.between(-0.05, 0.3), dice.between(-wide, wide)};
        for (int p = 0; p < terrain.partCount(); ++p) {
            const Body part = terrain.part(p);
            const auto touches = [&](const Body& at, bool sifted, Real& far) {
                Contact contact{};
                SimplexCache simplex{};
                const Within within{kBand, nullptr, far};
                const PlacedPart prism = placed(part), other = placed(at);
                return (sifted ? collideOnFacet({prism, coreOf(part)}, {other, coreOf(at)}, within, kOnBoundary,
                                                nullptr, simplex, contact)
                               : collideRound({prism, coreOf(part)}, {other, coreOf(at)}, within, nullptr, simplex,
                                              contact)) == TouchResult::Touching &&
                       contact.points[0].separation <= kBand;
            };
            Real far = 0, other = 0;
            if (touches(body, true, far) || far <= kBand) continue;
            ++tried;
            for (int k = 0; k < 4; ++k) {
                const Real spare = Real(0.999) * (far - kBand), turned = dice.between(0, 1) * spare;
                Vector3 way = dice.inCube(1), about = dice.inCube(1);
                Body moved = body;
                moved.position = body.position + ((spare - turned) / way.length()) * way;
                moved.orientation = Quaternion::fromRotationVector((turned / (about.length() * body.boundingRadius())) *
                                                                   about) *
                                    body.orientation;
                wrong += touches(moved, true, other),
                    close += body.shape->hull() ? !clearOf(part, moved, kBand) : touches(moved, false, other);
            }
        }
    }
    CHECK(tried > 5000 && wrong == 0, "%s у рельефа: запас %d раз, касаний раньше срока %d", kNames[int(kind)], tried,
          wrong);
    CHECK(close == 0, "%s у рельефа: без отсева касание есть раньше срока %d раз", kNames[int(kind)], close);
}

// Память пар (запас, оси, симплексы) ответа не меняет: касания те же, что у поиска с нуля. Тела едут и крутятся над
// рельефом, turning — стоят, а качается он сам.
void memoryChangesNothing(bool turning) {
    constexpr Real kBand = kSpeculativeDistance + kContactDistance,
                   kEdge = Real(1e-5); // м: на краю полосы решает округление
    Dice dice;
    int lost = 0, extra = 0, seen = 0;
    for (int scene = 0; scene < 6; ++scene) {
        std::vector<Body> bodies{CompoundBodyBuilder::ground(bumpy(dice, 0.08), Real(0.3))};
        std::vector<Vector3> move{{}}, turn{{Real(0.012), Real(0.004), Real(-0.009)}};
        for (int i = 0; i < 20; ++i) {
            Body& body = bodies.emplace_back(anyOf(Kind(i % 5), dice));
            body.position = {dice.between(-0.5, 0.5), dice.between(0, 0.4), dice.between(-0.5, 0.5)},
            body.orientation = dice.turn();
            move.push_back(i % 3 ? dice.inCube(0.006) : Vector3{}),
                turn.push_back(i % 4 ? dice.inCube(0.03) : Vector3{});
        }
        Search kept;
        for (int frame = 0; frame < 60; ++frame) {
            Search fresh;
            kept.collect(bodies), fresh.collect(bodies);
            const auto missing = [&](const Search& in, const Search& from) {
                int count = 0;
                const auto keys = in.keys();
                for (const Contact& contact : from.now.contacts) {
                    float least = contact.points[0].separation;
                    for (int k = 1; k < contact.pointCount; ++k)
                        least = std::min(least, contact.points[size_t(k)].separation);
                    count += least < kBand - kEdge && !std::binary_search(keys.begin(), keys.end(),
                                                                          Search::Key{contact.key[0], contact.key[1],
                                                                                      contact.key[2], contact.key[3]});
                }
                return count;
            };
            lost += missing(kept, fresh), extra += missing(fresh, kept), seen += int(fresh.now.contacts.size());
            for (size_t i = turning ? 0 : 1; i < (turning ? 1 : bodies.size()); ++i) {
                if (frame % 20 == 10) move[i] = -move[i], turn[i] = -turn[i];
                bodies[i].position += move[i],
                    bodies[i].orientation = Quaternion::fromRotationVector(turn[i]) * bodies[i].orientation;
            }
        }
    }
    CHECK(seen > 10000 && lost == 0 && extra == 0, "рельеф%s: касаний %d, память потеряла %d, добавила %d",
          turning ? " качается" : "", seen, lost, extra);
}

// Рельеф из случайных треугольников: ближайшее к круглому телу место обязана взять хоть одна призма. Сосед через общее
// ребро отдаёт ребро тому, над кем оно, и если бы не отдал никто, тело провалилось бы в стык.
void terrainHasNoHoles(Kind round, Real bump) {
    Dice dice;
    int tried = 0, holes = 0;
    for (int mesh = 0; mesh < 3; ++mesh) {
        const Body terrain = CompoundBodyBuilder::ground(
            bumpy(dice, bump), Real(0.002)); // тоньше — чтобы призмы не торчали из-под соседей
        for (int i = 0; i < 40; ++i) {
            Body body = anyOf(round, dice);
            body.orientation = dice.coin()
                                   ? dice.turn()
                                   : Quaternion::fromRotationVector({Real(1.5708) + dice.between(-0.1, 0.1), 0, 0});
            body.position = {dice.between(-0.3, 0.3), 1.2, dice.between(-0.3, 0.3)};
            const Real wanted = dice.between(0, 0.015);
            Real distance = 1;
            for (int k = 0; k < 40 && kp::abs(distance - wanted) > 1e-6; ++k) {
                if (k) body.position.y -= distance < 0 ? Real(-0.01) : Real(0.9) * (distance - wanted);
                distance = 1e9;
                for (int p = 0; p < terrain.partCount(); ++p) {
                    const ClosestPoints now = closestPoints(*(*terrain.parts)[size_t(p)].shape, terrain.partPose(p),
                                                            *body.shape, body.shapePose());
                    distance = std::min(distance, now.coresOverlap ? Real(-1) : now.distance);
                }
            }
            if (distance < 0) continue;
            Real least = 1e9;
            for (int p = 0; p < terrain.partCount(); ++p) {
                Contact contact{};
                SimplexCache simplex{};
                Real far = 0;
                const Within within{kSpeculativeDistance + kContactDistance, nullptr, far};
                const ShapedPart ground{placed(terrain.part(p)), coreOf(terrain.part(p))};
                if (collideOnFacet(ground, {placed(body), coreOf(body)}, within, kOnBoundary, nullptr, simplex,
                                   contact) != TouchResult::Touching)
                    continue;
                for (size_t k = 0; k < contact.pointCount; ++k)
                    least = std::min(least, Real(contact.points[k].separation));
            }
            ++tried, holes += kp::abs(least - distance) > 1e-3;
        }
    }
    CHECK(tried > 60 && holes == 0, "%s над рельефом с неровностью %.2f м: мест, которые никто не взял, %d из %d",
          kNames[int(round)], double(bump), holes, tried);
}

// Цилиндр поперёк острого гребня лежит на ребре, войдя в него на deep, м: нормаль — вверх, а зазор — настоящий.
void cylinderOnRidge(Real deep) {
    const Body terrain = CompoundBodyBuilder::ground(
        {{{0, 0, -0.5}, {0, 0, 0.5}, {-0.1, -0.3, 0}, {0.1, -0.3, 0}}, {{0, 2, 1}, {0, 1, 3}}}, Real(0.01));
    Body body = Body::cylinder(0.2, 0.05, 1000, {0.02, Real(0.05) - deep, 0.03});
    body.orientation = Quaternion::fromRotationVector({0, 0, kPi / 2});
    Search search;
    search.collect({terrain, body});
    float least = 1, up = 0;
    for (const Contact& contact : search.now.contacts)
        for (int k = 0; k < contact.pointCount; ++k)
            if (contact.points[size_t(k)].separation < least)
                least = contact.points[size_t(k)].separation, up = contact.normal.y;
    CHECK(up > 0.99999f, "цилиндр на гребне: нормаль вверх %.6f", double(up));
    CHECK_NEAR(double(least), -double(deep), 1e-6);
}

// По ровной сетке треугольников круглое тело катится так же, как по плите: рёбра под ним — не ступеньки.
void rollsOverSeams(Kind round) {
    const auto roll = [&](bool mesh) {
        World world;
        world.method = StepMethod::Realtime;
        TriangleMesh ground;
        for (int k = 0; k < 9; ++k)
            for (int i = 0; i < 21; ++i) ground.vertices.push_back({(i - 2) * 0.21, 0, (k - 4) * 0.19});
        for (int k = 0; k + 1 < 9; ++k)
            for (int i = 0; i + 1 < 21; ++i) {
                const int a = k * 21 + i, c = a + 21;
                ground.triangles.push_back({a, c, a + 1}), ground.triangles.push_back({a + 1, c, c + 1});
            }
        world.addBody(mesh ? CompoundBodyBuilder::ground(ground, Real(0.3)) : slab(10));
        Body body = round == Kind::sphere    ? Body::sphere(0.1, 1000)
                    : round == Kind::capsule ? Body::capsule(0.1, 0.1, 1000)
                                             : Body::cylinder(0.1, 0.1, 1000);
        body.position = {0, 0.1, 0.013}, body.orientation = Quaternion::fromRotationVector({kPi / 2, 0, 0});
        body.linearMomentum = {2 / body.mass.inverseMass, 0, 0},
        body.angularMomentum = {0, 0, -20 / body.mass.inverseInertia.y}; // ось y тела — вдоль z мира
        const BodyId id = world.addBody(body);
        run(world, 60);
        return world.body(id);
    };
    const Body plane = roll(false), mesh = roll(true);
    CHECK((plane.position - mesh.position).length() < 2e-3, "%s: по сетке — не как по плите, разница %.3g мм",
          kNames[int(round)], 1e3 * double((plane.position - mesh.position).length()));
    CHECK_NEAR(double(plane.position.x), 2.0, 1e-3);
}

} // namespace

void contactSearchTests() {
    neighboursMatchOracle(), fastPartsMeet(), partOrder(), contactsMatchAllPairs();
    wholeFace(), speculativeBand(), cachedAxis(), finiteFeatures();
    rotatingSweep(), fastObstacle();
    for (const Kind other : {Kind::box, Kind::hull, Kind::sphere, Kind::capsule, Kind::cylinder})
        for (const Kind round : {Kind::sphere, Kind::capsule, Kind::cylinder})
            roundsMatchGjk(other, round, round == Kind::cylinder && int(other) < 2 ? Real(2e-3) : Real(2e-4));
    segmentNearCylinder();
    facetTakesLowest(Kind::box), facetTakesLowest(Kind::hull);
    for (const Kind kind : {Kind::box, Kind::hull, Kind::sphere, Kind::capsule, Kind::cylinder}) facetSpareHolds(kind);
    memoryChangesNothing(false), memoryChangesNothing(true);
    cylinderOnRidge(Real(2e-4)), cylinderOnRidge(Real(5e-4));
    for (const Kind round : {Kind::sphere, Kind::capsule, Kind::cylinder}) {
        for (const Real bump : {0.0, 0.08}) terrainHasNoHoles(round, bump);
        rollsOverSeams(round);
    }
}
