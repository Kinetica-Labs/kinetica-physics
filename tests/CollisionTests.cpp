#include "collision/PairFinder.hpp"
// Проверки слоя collision: дерево поиска пар.

#include "Check.hpp"

#include "collision/ContactPair.hpp"
#include "collision/SceneQuery.hpp"
#include "body/CompoundBodyBuilder.hpp"

#include <algorithm>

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
            body.linearMomentum = (1 / body.mass.inverseMass) *
                                  Vector3{4 * uniform(random) - 2, 4 * uniform(random) - 2, 4 * uniform(random) - 2};
            bodies.push_back(body);
        }
        const std::vector<ContactPair> found = PairFinder(bodies, gravity).pairs(Real(1) / 60);
        size_t next = 0;
        bool same = true;
        for (int i = 0; i < int(bodies.size()); ++i)
            for (int j = i + 1; j < int(bodies.size()); ++j)
                if (examinePair(bodies, i, j, gravity, Real(1) / 60))
                    same = same && next < found.size() && found[next].a == i && found[next++].b == j;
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
        CHECK(tree.height() <= int(1.44 * std::log2(double(count)) + 2), "высота %d при %d листьях", tree.height(),
              count);
        int visited = 0;
        tree.query({{Real(-1), -1, -1}, {Real(count), 2, 2}}, [&](int) { ++visited; });
        CHECK(visited == count, "запрос по всему объёму вернул %d листьев из %d", visited, count);
    }
}

} // namespace

// Пары пересекшихся брусков полным перебором, i < j.
static std::vector<std::pair<int, int>> overlapsOf(const std::vector<Bounds>& boxes) {
    std::vector<std::pair<int, int>> pairs;
    for (int i = 0; i < int(boxes.size()); ++i)
        for (int j = i + 1; j < int(boxes.size()); ++j)
            if (overlapping(boxes[size_t(i)], boxes[size_t(j)])) pairs.emplace_back(i, j);
    return pairs;
}

// Пары, которые выдало дерево: i < j, по порядку, с повторами, если они есть.
static std::vector<std::pair<int, int>> pairsOf(const DynamicTree& tree) {
    std::vector<std::pair<int, int>> pairs;
    tree.queryPairs([&](int a, int b) { pairs.emplace_back(std::min(a, b), std::max(a, b)); });
    std::sort(pairs.begin(), pairs.end());
    return pairs;
}

// Эталон — все i<j с включённой границей AABB. Сортировка сохраняет возможные дубликаты.
static void treeEmitsEachOverlapOnce() {
    const Bounds cube{{0, 0, 0}, {1, 1, 1}};
    const Bounds corner{{1, 1, 1}, {2, 2, 2}};
    const Bounds point{{1, 1, 1}, {1, 1, 1}};
    const Bounds far{{3, 3, 3}, {4, 4, 4}};
    for (const auto& boxes : std::vector<std::vector<Bounds>>{
             {}, {cube}, {cube, far}, {cube, corner, point, far}, std::vector<Bounds>(32, cube)}) {
        DynamicTree tree;
        for (int i = int(boxes.size()) - 1; i >= 0; --i) tree.insert(boxes[size_t(i)], i);
        const auto expected = overlapsOf(boxes), actual = pairsOf(tree);
        CHECK(actual == expected, "дерево: %zu пар, ожидалось %zu", actual.size(), expected.size());
    }
}

// Случайные числа с постоянным зерном (splitmix64): одни и те же на любой машине.
static Real unitRandom(std::uint64_t& state) {
    std::uint64_t z = (state += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull, z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return Real((z ^ (z >> 31)) >> 11) / Real(1ull << 53);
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
            tree.remove(leaf[size_t(i)]), boxes[size_t(i)] = box(20),
                                          leaf[size_t(i)] = tree.insert(boxes[size_t(i)], i);
        const auto expected = overlapsOf(boxes), actual = pairsOf(tree);
        CHECK(actual == expected, "круг %d: дерево дало %zu пар, перебор %zu", round, actual.size(), expected.size());
        CHECK(tree.height() <= 1.44 * std::log2(300.0) + 2, "круг %d: высота дерева %d", round, tree.height());
    }
}

// Фильтр столкновений (Body::filter): пары нет, если ignores одного тела содержит бит marks другого или у тел одна
// группа group > 0; нули — тело касается всего. Куб стоит на полу: по каждой строке таблицы пара либо есть, либо нет.
// Луч от тела (castRay с excluded) не видит тел, которых это тело не касается.
static void filterExcludesPairs() {
    struct Case {
        CollisionFilter floor, box;
        bool touch;
    };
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
        std::vector<Body> bodies = {Body::box({5, 0.5, 5}, 0, {0, -0.5, 0}),
                                    Body::box({0.5, 0.5, 0.5}, 1000, {0, 0.5, 0})};
        bodies[0].filter = c.floor, bodies[1].filter = c.box;
        const bool found = !PairFinder(bodies, {0, Real(-9.81), 0}).pairs(Real(1) / 60).empty();
        CHECK(found == c.touch, "пол {%d %d %d}, куб {%d %d %d}: пара %s", int(c.floor.marks), int(c.floor.ignores),
              c.floor.group, int(c.box.marks), int(c.box.ignores), c.box.group, found ? "найдена" : "не найдена");
        const CastHit below = castRay(bodies, {{0, 3, 0}, {0, -1, 0}}, &bodies[1]);
        CHECK(bool(below) == c.touch, "луч от куба вниз %s пол, а куб его %s", below ? "видит" : "не видит",
              c.touch ? "касается" : "не касается");
    }
}

void collisionTests() {
    treeFindsEveryPair();
    treeEmitsEachOverlapOnce();
    treeStaysBalanced();
    treeRemovesAndReinsertsLeaves();
    filterExcludesPairs();
}
