#include <collision/PairFinder.h>
// Проверки слоя collision: дерево поиска пар.

#include "Check.h"

#include <collision/ContactPair.h>
#include <collision/ManifoldMemory.h>
#include <collision/RayCast.h>
#include <collision/SeparationMemory.h>
#include <body/CompoundBodyBuilder.h>
#include <world/World.h>

#include <algorithm>

#include <cmath>
#include <cstdint>

using namespace kp;

namespace {

double uniform(std::uint64_t& state) { // детерминированный генератор, [0, 1)
    state = state * 6364136223846793005ull + 1442695040888963407ull;
    return double(state >> 11) / double(1ull << 53);
}

// Дерево обязано давать тот же список пар, что перебор всех пар: оно лишь отбрасывает тела,
// которые заведомо далеко. Проверяется на облаках движущихся кубов и шаров разной плотности.
void treeFindsEveryPair() {
    std::uint64_t random = 7;
    const Vector3 gravity{0, -9.81, 0};
    int pairs = 0;
    for (int scene = 0; scene < 40; ++scene) {
        const int count = 2 + scene * 5;
        const double side = 0.3 + 0.05 * scene;
        std::vector<Body> bodies = {Body::box({50, 0.5, 50}, 0, {0, -0.5, 0})};
        for (int k = 0; k < count; ++k) {
            const Real half = Real(0.05 + 0.1 * uniform(random));
            Body body = k % 2 ? Body::box({half, half, half}, 1000) : Body::sphere(half, 1000);
            body.position = {side * uniform(random), half + side * uniform(random), side * uniform(random)};
            body.linearMomentum = (1 / body.mass.inverseMass) * Vector3{4 * uniform(random) - 2, 4 * uniform(random) - 2, 4 * uniform(random) - 2};
            bodies.push_back(body);
        }
        const std::vector<ContactPair> found = PairFinder(bodies, gravity).pairs(Real(1) / 60);
        size_t next = 0;
        bool same = true;
        for (int i = 0; i < int(bodies.size()); ++i)
            for (int j = i + 1; j < int(bodies.size()); ++j)
                if (examinePair(bodies, i, j, gravity, Real(1) / 60)) same = same && next < found.size() && found[next].a == i && found[next++].b == j;
        CHECK(same && next == found.size(), "сцена %d: дерево нашло %zu пар, перебор — другие", scene, found.size());
        pairs += int(found.size());
    }
    CHECK(pairs > 1000, "сцены слишком редкие: всего %d пар", pairs);
}

// Дерево выровнено: высота не больше 1,44 log₂ n + 2 даже при вставке тел по порядку вдоль прямой —
// худшем порядке для дерева без поворотов, где высота была бы равна числу тел.
void treeStaysBalanced() {
    for (int count : {10, 100, 1000, 10000}) {
        DynamicTree tree;
        for (int k = 0; k < count; ++k) tree.insert({{Real(k), 0, 0}, {Real(k) + Real(0.5), 1, 1}}, k);
        CHECK(tree.height() <= int(1.44 * std::log2(double(count)) + 2), "высота %d при %d листьях", tree.height(), count);
        int visited = 0;
        tree.query({{Real(-1), -1, -1}, {Real(count), 2, 2}}, [&](int) { ++visited; });
        CHECK(visited == count, "запрос по всему объёму вернул %d листьев из %d", visited, count);
    }
}

// Для каждой точки площадки x — ближайшая к ней точка площадки y: наибольшее расстояние между ними и
// наибольшая разница их зазоров. Номера точек не сравниваются: у равных граней поиск берёт опорной
// то грань A, то грань B, и одна и та же точка получает разные номера.
struct Mismatch {
    Real place = 0, separation = 0;
};
Mismatch mismatchOf(const ContactManifold& x, const ContactManifold& y) {
    Mismatch worst;
    const auto middle = [](const ContactPoint& p) { return Real(0.5) * (p.onA + p.onB); };
    for (int i = 0; i < x.count; ++i) {
        int nearest = 0;
        for (int j = 1; j < y.count; ++j)
            if ((middle(x.points[size_t(i)]) - middle(y.points[size_t(j)])).length() < (middle(x.points[size_t(i)]) - middle(y.points[size_t(nearest)])).length()) nearest = j;
        worst.place = std::max(worst.place, (middle(x.points[size_t(i)]) - middle(y.points[size_t(nearest)])).length());
        worst.separation = std::max(worst.separation, Real(std::fabs(x.points[size_t(i)].separation - y.points[size_t(nearest)].separation)));
    }
    return worst;
}

// Площадка, которую память несёт за телами (ManifoldMemory), обязана совпасть со свежим поиском: при
// сдвиге пары в пределах допуска зазоры те же, а места точек расходятся не больше чем на сдвиг,
// делённый на синус угла между рёбрами (здесь не меньше 0,29 — допуск × 4). За допуском по сдвигу,
// по росту пути сближения или с другой формой запись не годится.
void carriedManifoldMatchesSearch() {
    std::uint64_t random = 11;
    const Vector3 gravity{0, -9.81, 0};
    const Real h = Real(1) / 240, tolerance = Real(2e-4);
    const auto within = [&](double size) { return Vector3{Real(size * (2 * uniform(random) - 1)), Real(size * (2 * uniform(random) - 1)), Real(size * (2 * uniform(random) - 1))}; };
    int carriedPairs = 0;
    for (int trial = 0; trial < 200; ++trial) {
        // Куб лежит на другом со сдвигом и поворотом вокруг вертикали: в площадке и вершины, и пересечения рёбер.
        const double angle = 0.3 + 0.9 * uniform(random);
        std::vector<Body> bodies = {Body::box({0.2, 0.2, 0.2}, 1000, {0, 0.2, 0}), Body::box({0.2, 0.2, 0.2}, 1000, {Real(0.25 * uniform(random)), Real(0.5999), Real(0.25 * uniform(random))})};
        bodies[1].orientation = Quaternion{Real(std::cos(angle / 2)), 0, Real(std::sin(angle / 2)), 0};
        const std::optional<ContactPair> found = examinePair(bodies, 0, 1, gravity, h);
        const std::optional<ManifoldMemory::Entry> entry = found ? ManifoldMemory::entryOf(*found, bodies[0], bodies[1]) : std::nullopt;
        if (!entry) continue;
        ManifoldMemory memory;
        memory.tolerance = tolerance;
        memory.replace(StepArray<const ManifoldMemory::Entry*>(1, &*entry));
        const Vector3 turn = within(4e-5);
        bodies[1].position += within(4e-5), bodies[1].orientation = (Quaternion{1, turn.x, turn.y, turn.z} * bodies[1].orientation).unit();
        const ManifoldMemory::Entry* known = memory.valid({0, 1, 0, 0}, bodies[0], bodies[1], found->reach);
        CHECK(known != nullptr, "проба %d: запись не годится при сдвиге в пределах допуска", trial);
        const std::optional<ContactPair> fresh = examinePair(bodies, 0, 1, gravity, h);
        if (!known || !fresh) continue;
        const Mismatch worst = mismatchOf(ManifoldMemory::carried(*known, bodies[0], bodies[1], found->reach).manifold, fresh->manifold);
        CHECK(fresh->manifold.count >= 2 && worst.separation < Real(1e-6) && worst.place < 4 * tolerance, "проба %d: зазоры расходятся на %.2e м, места точек на %.2e м", trial,
              double(worst.separation), double(worst.place));
        CHECK(memory.valid({0, 1, 0, 0}, bodies[0], bodies[1], found->reach + 2 * tolerance) == nullptr, "проба %d: запись годится при выросшем пути сближения", trial);
        CHECK(memory.valid({0, 1, 0, 0}, bodies[0], Body::box({0.2, 0.2, 0.2}, 1000, bodies[1].position), found->reach) == nullptr, "проба %d: запись досталась телу с другой формой", trial);
        bodies[1].position.x += 2 * tolerance;
        CHECK(memory.valid({0, 1, 0, 0}, bodies[0], bodies[1], found->reach) == nullptr, "проба %d: запись годится при сдвиге за допуском", trial);
        ++carriedPairs;
    }
    CHECK(carriedPairs > 150, "площадок по грани слишком мало: %d из 200", carriedPairs);
}

} // namespace

// Эталон — все i<j с включённой границей AABB. Сортировка сохраняет возможные дубликаты.
static void treeEmitsEachOverlapOnce() {
    const Bounds cube{{0, 0, 0}, {1, 1, 1}};
    const Bounds corner{{1, 1, 1}, {2, 2, 2}};
    const Bounds point{{1, 1, 1}, {1, 1, 1}};
    const Bounds far{{3, 3, 3}, {4, 4, 4}};
    for (const auto& boxes : std::vector<std::vector<Bounds>>{{}, {cube}, {cube, far},
             {cube, corner, point, far}, std::vector<Bounds>(32, cube)}) {
        DynamicTree tree;
        std::vector<std::pair<int, int>> expected, actual;
        for (int i = int(boxes.size()) - 1; i >= 0; --i) tree.insert(boxes[size_t(i)], i);
        for (int i = 0; i < int(boxes.size()); ++i)
            for (int j = i + 1; j < int(boxes.size()); ++j)
                if (overlapping(boxes[size_t(i)], boxes[size_t(j)])) expected.emplace_back(i, j);
        tree.queryPairs([&](int a, int b) { actual.emplace_back(std::min(a, b), std::max(a, b)); });
        std::sort(actual.begin(), actual.end());
        CHECK(actual == expected, "дерево: %zu пар, ожидалось %zu", actual.size(), expected.size());
    }
}

// Случайные числа с постоянным зерном (splitmix64): одни и те же на любой машине.
static Real unitRandom(std::uint64_t& state) {
    std::uint64_t z = (state += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull, z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return Real((z ^ (z >> 31)) >> 11) / Real(1ull << 53);
}

// Пары пересекшихся брусков полным перебором, i < j.
static std::vector<std::pair<int, int>> overlapsOf(const std::vector<Bounds>& boxes) {
    std::vector<std::pair<int, int>> pairs;
    for (int i = 0; i < int(boxes.size()); ++i)
        for (int j = i + 1; j < int(boxes.size()); ++j)
            if (overlapping(boxes[size_t(i)], boxes[size_t(j)])) pairs.emplace_back(i, j);
    return pairs;
}

// Листья вынимаются и вставляются заново со сдвинутыми брусками: дерево обязано давать ровно пары полного
// перебора и оставаться выровненным (высота не больше 1,44 log₂ n + 2).
static void treeRemovesAndReinsertsLeaves() {
    std::uint64_t seed = 7;
    const auto box = [&](Real span) {
        const Vector3 at{span * unitRandom(seed), span * unitRandom(seed), span * unitRandom(seed)};
        return Bounds{at, at + Vector3{1, 1, 1}};
    };
    std::vector<Bounds> boxes;
    std::vector<int> leaf;
    DynamicTree tree;
    for (int i = 0; i < 300; ++i) boxes.push_back(box(20)), leaf.push_back(tree.insert(boxes.back(), i));
    for (int round = 0; round < 20; ++round) {
        for (int i = round % 3; i < int(boxes.size()); i += 3 + round % 4)
            tree.remove(leaf[size_t(i)]), boxes[size_t(i)] = box(20), leaf[size_t(i)] = tree.insert(boxes[size_t(i)], i);
        std::vector<std::pair<int, int>> actual;
        tree.queryPairs([&](int a, int b) { actual.emplace_back(std::min(a, b), std::max(a, b)); });
        std::sort(actual.begin(), actual.end());
        const auto expected = overlapsOf(boxes);
        CHECK(actual == expected, "круг %d: дерево дало %zu пар, перебор %zu", round, actual.size(), expected.size());
        CHECK(tree.height() <= 1.44 * std::log2(300.0) + 2, "круг %d: высота дерева %d", round, tree.height());
    }
}

// Память кандидатов при случайных сдвигах тел: в кандидатах каждая пара, чьи нынешние бруски пересеклись, и
// список упорядочен без повторов. Брусок тела — куб вокруг охватывающего шара плюс путь и запас.
static void candidateMemoryKeepsEveryOverlap() {
    std::uint64_t seed = 11;
    std::vector<Body> bodies;
    for (int i = 0; i < 200; ++i) bodies.push_back(Body::box({0.5, 0.5, 0.5}, 1, {12 * unitRandom(seed), 12 * unitRandom(seed), 12 * unitRandom(seed)}));
    StepArray<Real> reach(bodies.size(), Real(0.01));
    const auto boundsOf = [&](int i, Real slack) {
        const Real r = bodies[size_t(i)].boundingRadius() + reach[size_t(i)] + slack;
        return Bounds{bodies[size_t(i)].position - Vector3{r, r, r}, bodies[size_t(i)].position + Vector3{r, r, r}};
    };
    CandidateMemory memory;
    for (int round = 0; round < 30; ++round) {
        for (size_t i = round % 5; i < bodies.size(); i += 2 + size_t(round % 3)) {
            bodies[i].position += Real(round % 2 ? 0.002 : 0.3) * Vector3{unitRandom(seed) - Real(0.5), unitRandom(seed) - Real(0.5), unitRandom(seed) - Real(0.5)};
            reach[i] = Real(0.01) + Real(0.05) * unitRandom(seed);
        }
        const std::vector<CandidateMemory::Pair>& candidates = memory.update(bodies, reach, boundsOf);
        std::vector<Bounds> tight;
        for (int i = 0; i < int(bodies.size()); ++i) tight.push_back(boundsOf(i, 0));
        int missing = 0;
        for (const auto& pair : overlapsOf(tight)) missing += !std::binary_search(candidates.begin(), candidates.end(), pair);
        CHECK(missing == 0, "круг %d: в кандидатах нет %d пересекшихся пар", round, missing);
        CHECK(std::adjacent_find(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) { return !(a < b); }) == candidates.end(), "круг %d: кандидаты не упорядочены или повторяются", round);
    }
}

// Фильтр столкновений (Body::filter): пары нет, если ignores одного тела содержит бит marks другого или у тел одна
// группа group > 0; нули — тело касается всего. Куб стоит на полу: по каждой строке таблицы пара либо есть, либо нет.
// Луч от тела (castRay с excluded) не видит тел, которых это тело не касается.
static void filterExcludesPairs() {
    struct Case { CollisionFilter floor, box; bool touch; };
    const Case cases[] = {
        {{}, {}, true},
        {{1, 0, 0}, {0, 1, 0}, false}, // куб не касается метки 1, она у пола
        {{0, 2, 0}, {2, 0, 0}, false}, // пол не касается метки 2, она у куба
        {{1, 0, 0}, {0, 2, 0}, true},  // куб не касается другой метки
        {{0, 0, 3}, {0, 0, 3}, false}, // одна группа — звенья одного робота
        {{0, 0, 3}, {0, 0, 4}, true},
        {{0, 0, -1}, {0, 0, -1}, true}, // группа не больше нуля — не группа
    };
    for (const Case& c : cases) {
        std::vector<Body> bodies = {Body::box({5, 0.5, 5}, 0, {0, -0.5, 0}), Body::box({0.5, 0.5, 0.5}, 1000, {0, 0.5, 0})};
        bodies[0].filter = c.floor, bodies[1].filter = c.box;
        const bool found = !PairFinder(bodies, {0, Real(-9.81), 0}).pairs(Real(1) / 60).empty();
        CHECK(found == c.touch, "пол {%d %d %d}, куб {%d %d %d}: пара %s", int(c.floor.marks), int(c.floor.ignores), c.floor.group, int(c.box.marks),
              int(c.box.ignores), c.box.group, found ? "найдена" : "не найдена");
        const RayHit below = castRay(bodies, {{0, 3, 0}, {0, -1, 0}}, &bodies[1]);
        CHECK(bool(below) == c.touch, "луч от куба вниз %s пол, а куб его %s", below ? "видит" : "не видит", c.touch ? "касается" : "не касается");
    }
}

// Составное тело из трёх тонких палок разной длины и направления: охватывающий шар каждой много больше самой палки, поэтому
// пар с близкими шарами и далёкими формами среди частей много.
static Body barOfThree(Vector3 at) {
    return CompoundBodyBuilder::compound({Body::box({0.4, 0.02, 0.02}, 500, at + Vector3{0, -0.1, 0}), Body::box({0.02, 0.3, 0.02}, 500, at),
                                          Body::box({0.02, 0.02, 0.35}, 500, at + Vector3{0, 0.1, 0})});
}

// Память разделённых пар частей: пока запись держится, поиск с нуля пару тоже отвергает — как бы тела ни сдвигались и ни
// вращались между поисками, шагами в доли миллиметра и в десятки сантиметров, при любом запасе reach. Записи собираются так же,
// как у PairFinder: удержанные остаются, найденные далёкими пишутся заново. Каждое слагаемое сдвига тела (сдвиг и поворот
// каждого из двух) проверяется кругом, в котором двигается только оно: без него запись держалась бы там, где пара уже близка.
// Общий сдвиг обоих тел расстояние между ними не меняет — в таком круге записи обязаны держаться.
static void separationMemoryHoldsOnlyFarPairs() {
    std::uint64_t seed = 31;
    std::vector<Body> bodies = {barOfThree({0, 0, 0}), barOfThree({0.1, 0.3, 0.02})};
    const Vector3 home[2] = {bodies[0].position, bodies[1].position};
    const auto wander = [&](size_t i, Vector3 jitter, Real shift) { // блуждает возле своего места, не дальше 0,3 м: пары то далёкие, то близкие
        const auto limited = [](Real offset) { return std::clamp(offset, Real(-0.3), Real(0.3)); };
        const Vector3 offset = bodies[i].position - home[i];
        bodies[i].position = home[i] + Vector3{limited(offset.x + shift * jitter.x), limited(offset.y + shift * jitter.y), limited(offset.z + shift * jitter.z)};
    };
    const auto spin = [&](size_t i, Vector3 jitter, Real angle) { bodies[i].orientation = (Quaternion::cayley(angle * jitter) * bodies[i].orientation).unit(); };
    SeparationMemory memory;
    int held = 0, heldTogether = 0, heldAlong = 0, searched = 0;
    for (int round = 0; round < 600; ++round) {
        // Круги шести видов: все шаги малы; большой сдвиг второго; большой поворот второго; большой сдвиг первого; большой поворот первого;
        // оба сдвигаются на один вектор.
        const int kind = round % 6;
        const Real small = Real(0.002), big = kind == 0 ? small : Real(0.6);
        const Vector3 jitter{unitRandom(seed) - Real(0.5), unitRandom(seed) - Real(0.5), unitRandom(seed) - Real(0.5)};
        wander(1, jitter, kind == 1 ? Real(0.2) : small), wander(0, jitter, kind == 3 ? Real(0.2) : small);
        if (kind == 5)
            for (Body& body : bodies) body.position += Real(0.5) * jitter;
        spin(1, jitter, kind == 2 ? big : small / 2), spin(0, {jitter.y, jitter.z, jitter.x}, kind == 4 ? big : small / 2);
        memory.track(true);
        const Real reach = Real(0.001) + Real(0.02) * unitRandom(seed);
        StepArray<const SeparationMemory::Entry*> next;
        StepArray<SeparationMemory::Entry> fresh;
        fresh.reserve(size_t(bodies[0].partCount() * bodies[1].partCount())); // указатели на новые записи не сдвигаются
        for (int p = 0; p < bodies[0].partCount(); ++p)
            for (int q = 0; q < bodies[1].partCount(); ++q) {
                const Body a = bodies[0].part(p), b = bodies[1].part(q);
                const SeparationMemory::Key key{0, 1, p, q};
                const SeparationMemory::Entry* entry = memory.holding(key, a, b, reach + kContactDistance, nullptr, fresh);
                const bool kept = entry != nullptr;
                FarBound separated;
                const bool far = !examinePairWithin(a, b, reach, kOnBoundary, &separated);
                CHECK(!kept || far, "круг %d, части %d и %d: запись держится, а пара не далёкая", round, p, q);
                held += kept, heldTogether += kept && kind == 5, ++searched;
                heldAlong += kept && (entry->positionA - a.position).lengthSquare() == 0; // запись перезаписана по нынешним позам: держит ось
                if (kept) next.push_back(entry);
                else if (separated.distance > 0) fresh.push_back(memory.entryOf(key, a, b, separated)), next.push_back(&fresh.back());
            }
        memory.replace(next);
    }
    CHECK(held > searched / 10, "запись держалась в %d проверках из %d: память ничего не пропускает", held, searched);
    CHECK(heldTogether > 100, "при общем сдвиге обоих тел записи держались %d раз: сдвиг считается за разницу", heldTogether);
    CHECK(heldAlong > 50, "ось держала запись %d раз: опорная плоскость записи ничего не пропускает", heldAlong);
}

// Тихая пара составных тел (QuietPairs): запись пропускает перебор пар частей, но список пар от этого не меняется — поиск с памятью (площадки не
// переносятся) даёт тот же список, что поиск без неё, бит в бит, как бы тела ни двигались: круги девяти видов — все шаги малы
// (запись держится много кругов подряд), большой сдвиг каждого из трёх тел, большой поворот каждого из трёх, и два круга подряд на месте — с
// нулевыми и с большими импульсами (растёт только путь сближения: пара частей, отсечённая деревом в первом, может стать живой во втором).
static void quietPairsKeepAnswerOf(std::vector<Body> bodies, std::uint64_t seed) {
    const Vector3 home[3] = {bodies[0].position, bodies[1].position, bodies[2].position};
    const Vector3 gravity{0, Real(-9.81), 0};
    ManifoldMemory memory;
    memory.tolerance = -1; // площадки не переносятся и у тел, которые не сдвинулись: перенос меняет числа пары, а проверяется только отсев
    int recorded = 0, different = 0;
    for (int round = 0; round < 2700; ++round) {
        const int kind = round % 9;
        const auto random = [&] { return Vector3{unitRandom(seed) - Real(0.5), unitRandom(seed) - Real(0.5), unitRandom(seed) - Real(0.5)}; };
        for (size_t i = 0; i < bodies.size(); ++i) {
            const Vector3 jitter = random();
            if (kind >= 7) { // тела стоят; растёт или нет только путь сближения
                const Real speed = kind == 7 ? Real(0) : Real(14) * unitRandom(seed);
                bodies[i].linearMomentum = speed * random(), bodies[i].angularMomentum = (speed / 40) * random();
                continue;
            }
            const bool bigStep = kind >= 1 && kind <= 3 && size_t(kind - 1) == i, bigSpin = kind >= 4 && kind <= 6 && size_t(kind - 4) == i;
            const Vector3 offset = bodies[i].position - home[i] + (bigStep ? Real(0.3) : Real(0.0015)) * jitter;
            bodies[i].position = home[i] + Vector3{std::clamp(offset.x, Real(-0.3), Real(0.3)), std::clamp(offset.y, Real(-0.3), Real(0.3)), std::clamp(offset.z, Real(-0.3), Real(0.3))};
            bodies[i].orientation = (Quaternion::cayley((bigSpin ? Real(0.6) : Real(0.001)) * Vector3{jitter.y, jitter.z, jitter.x}) * bodies[i].orientation).unit();
            bodies[i].linearMomentum = (Real(4) * unitRandom(seed)) * random();
            bodies[i].angularMomentum = Real(0.05) * random();
        }
        const Real h = Real(0.001) + Real(0.008) * unitRandom(seed);
        const std::vector<ContactPair> expected = PairFinder(bodies, gravity).pairs(h);
        PairFinder finder(bodies, gravity);
        finder.memory = &memory;
        const std::vector<ContactPair> got = finder.pairs(h);
        recorded += int(memory.quiet.size());
        bool same = got.size() == expected.size();
        for (size_t k = 0; same && k < got.size(); ++k)
            same = got[k].a == expected[k].a && got[k].b == expected[k].b && got[k].partA == expected[k].partA && got[k].partB == expected[k].partB && got[k].distance == expected[k].distance &&
                   got[k].manifold.count == expected[k].manifold.count;
        different += !same;
        CHECK(same, "круг %d: с памятью тихих пар найдено %d пар частей, без неё %d", round, int(got.size()), int(expected.size()));
    }
    CHECK(recorded > 150, "записей тихих пар за 2700 кругов %d: память ничего не пропускает", recorded);
    CHECK(different == 0, "списков, не совпавших с поиском без памяти: %d", different);
}

// Девять брусков в ряд: у такого тела есть дерево частей (CompoundBodyBuilder), пары частей отсекаются им по пути сближения.
static Body ladderOfNine(Vector3 at) {
    std::vector<Body> boxes;
    for (int k = 0; k < 9; ++k) boxes.push_back(Body::box({0.03, 0.03, 0.03}, 500, at + Vector3{Real(0.1) * Real(k) - Real(0.4), 0, 0}));
    return CompoundBodyBuilder::compound(boxes);
}

// Запас пары, отвергнутой по шарам: две палки торец к торцу (зазор 5 мм, шары врозь с запасом мм) и палка поперёк (шары пересекаются, формы дальше 8 см,
// пару отвергает GJK). Тела стоят — запись тихой пары есть; затем второе тело получает скорость, и путь сближения вырастает выше зазора торцов: запись,
// которая брала запас только у пары GJK (8 см), пропустила бы живую пару торцов.
static void quietPairsKeepSphereMargin() {
    const Vector3 gravity{0, Real(-9.81), 0};
    const Body a = CompoundBodyBuilder::compound({Body::box({0.2, 0.01, 0.01}, 500, {0, 0, 0}), Body::box({0.02, 0.02, 0.02}, 500, {0, 3, 0})});
    Body b = CompoundBodyBuilder::compound({Body::box({0.2, 0.01, 0.01}, 500, {0.405, 0, 0}), Body::box({0.01, 0.01, 0.2}, 500, {0, 0.1, 0})});
    ManifoldMemory memory;
    memory.tolerance = -1;
    int misses = 0, found = 0;
    for (int round = 0; round < 40; ++round) {
        b.linearMomentum = round % 2 == 0 ? Vector3{} : (Real(1) / b.mass.inverseMass) * Vector3{Real(2) + Real(0.1) * Real(round % 7), 0, 0};
        const std::vector<Body> bodies = {a, b};
        const std::vector<ContactPair> expected = PairFinder(bodies, gravity).pairs(Real(0.005));
        PairFinder finder(bodies, gravity);
        finder.memory = &memory;
        const std::vector<ContactPair> got = finder.pairs(Real(0.005));
        misses += got.size() != expected.size(), found += int(expected.size());
    }
    CHECK(misses == 0, "кругов, где память тихих пар потеряла пару частей: %d", misses);
    CHECK(found > 10, "пар частей за 40 кругов %d: торцы палок ни разу не сблизились на путь сближения", found);
}

static void quietPairsKeepAnswer() {
    quietPairsKeepSphereMargin();
    quietPairsKeepAnswerOf({barOfThree({0, 0, 0}), barOfThree({0.1, 0.3, 0.02}), barOfThree({-0.2, 0.1, 0.3})}, 123);
    quietPairsKeepAnswerOf({ladderOfNine({0, 0, 0}), ladderOfNine({0.03, 0.09, 0}), barOfThree({-0.2, 0.1, 0.3})}, 321);
}

// Полоса точек контакта (examinePairWithin, band): у пары внутри полосы площадка та же, что без неё, бит в бит; у пары в пределах пути сближения, но за
// полосой, площадки нет, а расстояние то же — пара остаётся в списке для перепроверки (MissedContacts); нулевая полоса даёт прежний ответ. Два куба,
// второй поднят над первым на зазор от 0,1 мм до 7,6 см и повёрнут вокруг вертикали: у всех точек площадки зазор равен подъёму.
void narrowBandKeepsNearPoints() {
    std::uint64_t random = 29;
    const Real reach = Real(0.05), band = Real(0.02);
    int inside = 0, pending = 0;
    for (int trial = 0; trial < 300; ++trial) {
        const Real lift = Real(0.0001 + 0.0759 * uniform(random));
        if (std::fabs(lift - (band + kContactDistance)) < Real(1e-5)) continue; // у границы полосы решает округление
        const double angle = 0.9 * uniform(random);
        std::vector<Body> bodies = {Body::box({0.2, 0.2, 0.2}, 1000, {0, 0.2, 0}), Body::box({0.2, 0.2, 0.2}, 1000, {Real(0.1 * uniform(random)), Real(0.6) + lift, Real(0.1 * uniform(random))})};
        bodies[1].orientation = Quaternion{Real(std::cos(angle / 2)), 0, Real(std::sin(angle / 2)), 0};
        const std::optional<ContactPair> before = examinePairWithin(bodies[0], bodies[1], reach);
        const std::optional<ContactPair> zero = examinePairWithin(bodies[0], bodies[1], reach, kOnBoundary, nullptr, 0);
        const std::optional<ContactPair> narrow = examinePairWithin(bodies[0], bodies[1], reach, kOnBoundary, nullptr, band);
        CHECK(bool(before) == bool(zero) && bool(before) == bool(narrow), "проба %d, подъём %.4f: пара найдена не у всех трёх вызовов", trial, double(lift));
        if (!before || !zero || !narrow) continue;
        CHECK(zero->manifold.count == before->manifold.count && zero->distance == before->distance, "проба %d: нулевая полоса меняет ответ", trial);
        CHECK(narrow->distance == before->distance, "проба %d: полоса меняет расстояние пары", trial);
        if (lift < band + kContactDistance) {
            ++inside;
            bool same = narrow->manifold.count == before->manifold.count && before->manifold.count >= 4;
            for (int k = 0; same && k < before->manifold.count; ++k) same = narrow->manifold.points[size_t(k)].separation == before->manifold.points[size_t(k)].separation;
            CHECK(same, "проба %d, подъём %.4f: площадка в полосе (%d точек) не совпала с полной (%d)", trial, double(lift), narrow->manifold.count, before->manifold.count);
        } else {
            ++pending;
            CHECK(narrow->manifold.count == 0, "проба %d, подъём %.4f: за полосой осталось %d точек", trial, double(lift), narrow->manifold.count);
        }
    }
    CHECK(inside > 20 && pending > 20, "проб в полосе %d, за полосой %d: мало входов", inside, pending);
}

// За один подшаг шар может полностью пересечь стенку. Геометрия в обеих концевых
// позах раздельна; односторонняя связь нужна ещё до пробного сдвига.
void narrowBandStopsCrossing() {
    for (Real v : {Real(-120), Real(0), Real(120), Real(240), Real(480)}) {
        World world;
        world.realtime = true, world.gravity = {};
        world.soft.substeps = 8, world.soft.contactUpdates = 1, world.soft.speculativeDistance = Real(0.02);
        world.addBody(Body::box({0.005, 1, 1}, 0, {}));
        Body ball = Body::sphere(0.01, 1000, {-0.15, 0, 0});
        ball.linearMomentum.x = v / ball.mass.inverseMass;
        const auto id = world.addBody(ball);
        world.step(Real(1) / 60);
        const Real x = world.body(id).position.x;
        if (v > 0) CHECK(x <= -0.015 + kContactDistance && x >= -0.015 - kContactDistance, "шар %g м/с, x=%g м у стенки x=-0,015 м", double(v), double(x));
        else CHECK_NEAR(x, Real(-0.15) + v / 60, 1e-10);
    }
}

// После смены наклона опирается противоположное ребро. Дрейф меньше 5 см,
// но две старые точки поднялись, пока в пол вошли две другие.
void recycledEdgeCoversDepth() {
    std::vector<Body> bodies{Body::box({1, 0.1, 1}, 0, {0, -0.1, 0}), Body::box({0.2, 0.1, 0.2}, 1000, {0, 0.1, 0})};
    ManifoldMemory memory;
    memory.tolerance = Real(0.05);
    PairFinder finder(bodies, {});
    finder.memory = &memory, finder.band = Real(0.02);
    for (Real angle : {Real(0.05), Real(-0.05)}) {
        bodies[1].orientation = Quaternion::fromRotationVector({0, 0, angle});
        const auto found = finder.pairs(0);
        Real depth = 0;
        for (const auto& pair : found)
            for (const auto& p : pair.manifold.points) depth = std::max(depth, -p.separation);
        const Real truth = overlapDepth(bodies[0], bodies[1]);
        CHECK(truth > Real(0.009) && std::fabs(truth - depth) <= kContactDistance, "ребро после поворота %g рад: геометрия %g м, точки %g м", double(angle), double(truth), double(depth));
    }
}

// У внутренней области плоской грани зазор равен высоте нижней вершины.
void finiteFaceUsesOnlyItsInterior() {
    const Body floor = Body::box({2, 1, 2}, 0, {0, -1, 0});
    for (Real gap : {Real(-0.007), Real(0.004), Real(0.035)}) {
        const Body cube = Body::box({0.1, 0.1, 0.1}, 1000, {0, 0.1 + gap, 0});
        for (int swap = 0; swap < 2; ++swap) {
            const auto p = examinePairWithin(swap ? cube : floor, swap ? floor : cube, 0.05, kOnBoundary, nullptr, 0.02);
            CHECK(bool(p), "пол и куб при зазоре %g м", double(gap));
            if (!p) continue;
            CHECK_NEAR(p->distance, std::max(Real(0), gap), 1e-12);
            CHECK_NEAR(p->manifold.normal.y, swap ? -1. : 1., 1e-12);
            CHECK(p->manifold.count == (gap < 0.02 ? 4 : 0), "зазор %g м, точек %d", double(gap), p->manifold.count);
            for (const auto& point : p->manifold.points) CHECK_NEAR(point.separation, gap, 1e-12);
        }
    }
    const Body outside = Body::box({0.1, 0.1, 0.1}, 1000, {2.3, 0.095, 0});
    CHECK(!examinePairWithin(floor, outside, 0.05, kOnBoundary, nullptr, 0.02), "грань конечна, куб за кромкой");
}

// Центральный неупругий удар. Без сил сумма импульсов двух шаров в кг·м/с
// постоянна; после касания относительная нормальная скорость обращается в ноль.
void preparedNormalBalancesLinearImpulse() {
    World world;
    world.realtime = true, world.gravity = {};
    world.soft.contactUpdates = 1, world.soft.substeps = 8, world.soft.speculativeDistance = Real(0.02);
    Body a = Body::sphere(0.1, 1000, {-0.1, 0, 0}), b = Body::sphere(0.1, 2000, {0.1, 0, 0});
    a.linearMomentum.x = 1 / a.mass.inverseMass;
    const Real momentum = a.linearMomentum.x;
    const auto ia = world.addBody(a), ib = world.addBody(b);
    world.step(Real(1) / 60);
    CHECK_NEAR(world.body(ia).linearMomentum.x + world.body(ib).linearMomentum.x, momentum, 1e-11);
    CHECK_NEAR(world.body(ib).linearVelocity().x - world.body(ia).linearVelocity().x, 0., 1e-10);
}

// В зазоре 20 мм при скорости 0,5 м/с и горизонте 0,1 с касание возможно
// только при сближении. Плечи строки — ближайшие точки исходных сфер.
void separatedWitnessUsesNormalMotion() {
    Body a = Body::sphere(0.1, 1000, {0, 0, 0}), b = Body::sphere(0.1, 1000, {0.22, 0, 0});
    for (Vector3 velocity : {Vector3{0.5, 0, 0}, Vector3{-0.5, 0, 0}, Vector3{0, 0.5, 0}}) {
        a.linearMomentum = (1 / a.mass.inverseMass) * velocity;
        const auto pair = examinePairWithin(a, b, 0.05, kOnBoundary, nullptr, 0.002, 0.1);
        CHECK(bool(pair) == (velocity.x > 0), "пара при скорости (%g, %g) м/с", double(velocity.x), double(velocity.y));
        if (!pair) continue;
        CHECK(pair->manifold.count == 1 && pair->manifold.points[0].id == kSeparatedWitness, "ожидалась одна строка до касания");
        CHECK_NEAR(pair->distance, 0.02, 1e-12);
        CHECK_NEAR(pair->manifold.points[0].onA.x, 0.1, 1e-12);
        CHECK_NEAR(pair->manifold.points[0].onB.x, 0.12, 1e-12);
    }
}

void sweptGjkChecksTheWholeInterval() {
    Body a = Body::box({0.1, 0.1, 0.1}, 1000), b = Body::box({0.1, 0.1, 0.1}, 1000, {0.22, 0, 0});
    const Real h = 0.1;
    a.linearMomentum.x = 1 / a.mass.inverseMass;
    for (Real speed : {Real(1), Real(-1)}) {
        b.linearMomentum.x = speed / b.mass.inverseMass;
        FarBound separated;
        const auto pair = examinePairWithin(a, b, 2 * h, kOnBoundary, &separated, 0.02, h);
        CHECK(bool(pair) == (speed < 0), "общее движение или встречный ход, vB=%g м/с", double(speed));
        if (speed > 0) {
            CHECK(separated.axis.lengthSquare() > 0, "ожидалась опорная ось GJK");
            CHECK_NEAR(separated.distance, 0.02, 1e-12);
        }
    }
    a.linearMomentum = b.linearMomentum = {};
    a.angularMomentum.z = 5 / a.mass.inverseInertia.z;
    const auto turning = examinePairWithin(a, b, maxPointSpeed(a) * h, kOnBoundary, nullptr, 0.02, h);
    CHECK(bool(turning), "вращающийся брусок может выбрать зазор 20 мм");
}

void collisionTests() {
    carriedManifoldMatchesSearch();
    treeFindsEveryPair();
    treeEmitsEachOverlapOnce();
    treeStaysBalanced();
    treeRemovesAndReinsertsLeaves();
    candidateMemoryKeepsEveryOverlap();
    separationMemoryHoldsOnlyFarPairs();
    quietPairsKeepAnswer();
    narrowBandKeepsNearPoints();
    narrowBandStopsCrossing();
    recycledEdgeCoversDepth();
    finiteFaceUsesOnlyItsInterior();
    preparedNormalBalancesLinearImpulse();
    separatedWitnessUsesNormalMotion();
    sweptGjkChecksTheWholeInterval();
    filterExcludesPairs();
}
