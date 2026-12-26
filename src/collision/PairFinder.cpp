#include "collision/PairFinder.hpp"

#include "collision/ReachBounds.hpp"
#include "memory/StepMemory.hpp"
#include "threads/WorkerPool.hpp"

#include <algorithm>
#include <limits>
#include <optional>
#include <utility>

namespace kp {
namespace {

// Полугабариты формы, повёрнутой на turn, вдоль осей, в которые turn переводит:
// повёрнутый брусок ядра (coreExtents) плюс скругление. Он охватывает форму, поэтому
// всё, что отсекает построенный по нему брусок, отвергла бы и узкая фаза.
Vector3 halfExtents(const ConvexShape& shape, const Quaternion& turn) {
    const Vector3 e = shape.coreExtents();
    const Vector3 x = turn.rotate({1, 0, 0});
    const Vector3 y = turn.rotate({0, 1, 0});
    const Vector3 z = turn.rotate({0, 0, 1});
    const auto along = [&](Real a, Real b, Real c) {
        return abs(a) * e.x + abs(b) * e.y + abs(c) * e.z + shape.radius;
    };
    return {along(x.x, y.x, z.x), along(x.y, y.y, z.y), along(x.z, y.z, z.z)};
}

// Брусок досягаемости тела (reachBoundsOf): если бруски двух тел не пересеклись,
// examinePair такую пару отверг бы. fastest — maxPointSpeed тела. У составного тела —
// общая часть бруска охватывающего шара и объединения брусков частей (halfExtents): шар
// пола 4 × 4 м (радиус 2,8 м) захватывал всю сцену, шар стойки — всё вокруг неё.
Bounds reachBounds(const Body& body, Real fastest, Vector3 gravity, Real h) {
    const ConvexShape& shape = *body.shape;
    const Bounds whole = reachBoundsOf(
        body.position, body.pose().orientation, shape.radius, [&](Vector3 d) { return shape.support(d); }, fastest,
        gravity, h, kContactDistance, 0);
    if (!body.parts) return whole;
    const Real reach = (fastest + gravity.length() * h) * h + kContactDistance;
    const Real far = std::numeric_limits<Real>::infinity();
    Bounds parts{{far, far, far}, {-far, -far, -far}};
    for (const Body::Part& part : *body.parts) {
        const Vector3 centre = body.position + body.orientation.rotate(part.placement.position);
        const Vector3 half = halfExtents(*part.shape, body.orientation * part.placement.orientation) +
                             Vector3{reach, reach, reach};
        parts = enclosing(parts, {centre - half, centre + half});
    }
    return {{std::max(whole.lower.x, parts.lower.x), std::max(whole.lower.y, parts.lower.y),
             std::max(whole.lower.z, parts.lower.z)},
            {std::min(whole.upper.x, parts.upper.x), std::min(whole.upper.y, parts.upper.y),
             std::min(whole.upper.z, parts.upper.z)}};
}

// Наибольшая скорость точки каждого тела за время h: нынешняя (maxPointSpeed) и прибавка от приложенных
// к телу силы и момента (forcedSpeedGain).
StepArray<Real> speedsOf(const std::vector<Body>& bodies, Real h) {
    StepArray<Real> fastest(bodies.size());
    for (size_t i = 0; i < bodies.size(); ++i) fastest[i] = maxPointSpeed(bodies[i]) + forcedSpeedGain(bodies[i], h);
    return fastest;
}

// Лист дерева охватывает досягаемость тела за h. Тела без формы пропускаются.
DynamicTree reachTree(const std::vector<Body>& bodies, const StepArray<Real>& fastest, Vector3 gravity, Real h) {
    DynamicTree tree;
    tree.reserve(int(bodies.size()));
    for (size_t i = 0; i < bodies.size(); ++i)
        if (bodies[i].shape) tree.insert(reachBounds(bodies[i], fastest[i], gravity, h), int(i));
    return tree;
}

} // namespace

DynamicTree PairFinder::tree(Real h) const { return reachTree(m_bodies, speedsOf(m_bodies, h), m_gravity, h); }

// Кандидаты — пары тел, чьи бруски досягаемости за время h пересеклись и которых не исключил фильтр
// (Body::filter) и отбор involving; отбирает их дерево брусков. Идут по возрастанию номеров: порядок пар не должен
// зависеть от формы дерева.
StepArray<std::pair<int, int>> PairFinder::candidates(Real h, const StepArray<Real>& fastest) const {
    StepArray<std::pair<int, int>> candidates;
    // Пара двух тел без массы контакта не даёт (examinePairWithin) — её не проверяют: стоящая пирамида из 385
    // спящих кубов без этого тратила на такие пары 1,45 мс за кадр, у Box3D спящие стоят микросекунды.
    const auto keep = [&](int a, int b) {
        const bool massless = m_bodies[a].isStatic() && m_bodies[b].isStatic();
        const bool wanted = !massless && (!involving || (*involving)[a] || (*involving)[b]);
        if (wanted && touches(m_bodies[a].filter, m_bodies[b].filter))
            candidates.emplace_back(std::min(a, b), std::max(a, b));
    };
    reachTree(m_bodies, fastest, m_gravity, h).queryPairs(keep);
    std::sort(candidates.begin(), candidates.end());
    return candidates;
}

namespace {

// Части составного тела по очереди как тела (Body::part), без счёта ссылок: копия Body::part
// трогает три shared_ptr — восемь атомарных операций, а на пару тел приходятся десятки пар
// частей и сотни тысяч за кадр. Заготовка части берётся один раз и без указателей тела
// (Body::bare), форма части — указатель без владения (она живёт в parts тела, пока живо тело).
// at(i) годится до следующего at; у простого тела — оно само, без заготовки.
class PartCursor {
public:
    explicit PartCursor(const Body& whole) : m_whole(whole), m_part(whole.parts ? whole.bare() : Body()) {}
    const Body& at(int index) {
        if (!m_whole.parts) return m_whole;
        const Body::Part& part = (*m_whole.parts)[index];
        m_part.shape = std::shared_ptr<const ConvexShape>(std::shared_ptr<const ConvexShape>(), part.shape.get());
        m_part.placement = part.placement;
        m_part.placed = true;
        return m_part;
    }

private:
    const Body& m_whole;
    Body m_part;
};

// Пары частей двух тел, из которых хотя бы одно составное: каждая часть одного с каждой частью
// другого. Если у одного из тел есть дерево частей, кандидатов отбирает оно; проверяет их тот же
// examinePair, и пары идут в том же порядке, поэтому ответ тот же, что у перебора.
StepArray<std::pair<int, int>> partPairs(const Body& a, const Body& b, Vector3 gravity, Real h) {
    StepArray<std::pair<int, int>> together;
    const Body& treed = a.partTree ? a : b;
    if (treed.partTree) {
        const Body& other = a.partTree ? b : a;
        // Наибольший путь сближения, какой examinePair насчитает паре частей этих тел.
        const Vector3 inverse = treed.mass.inverseInertia;
        const Real fastest = treed.linearVelocity().length() +
                             treed.angularMomentum.length() * std::max({inverse.x, inverse.y, inverse.z}) *
                                 treed.shape->boundingRadius() +
                             forcedSpeedGain(treed, h);
        PartCursor parts(other);
        for (int q = 0; q < other.partCount(); ++q) {
            const Body& part = parts.at(q);
            const Vector3 centre = frameOf(treed).localPoint(part.pose().position);
            const Real reach = (fastest + maxPointSpeed(part) + forcedSpeedGain(part, h) + gravity.length() * h) * h +
                               kContactDistance;
            // Часть — брусок в осях treed (halfExtents), не шире
            // охватывающего шара: шар части-пола брал все части звена.
            const Vector3 box = halfExtents(*part.shape, treed.orientation.conjugate() * part.pose().orientation);
            const Real radius = part.shape->boundingRadius();
            const Vector3 grow{std::min(box.x, radius) + reach, std::min(box.y, radius) + reach,
                               std::min(box.z, radius) + reach};
            treed.partTree->query({centre - grow, centre + grow}, [&](int p) {
                together.push_back(a.partTree ? std::make_pair(p, q) : std::make_pair(q, p));
            });
        }
        std::sort(together.begin(), together.end());
    } else {
        for (int p = 0; p < a.partCount(); ++p)
            for (int q = 0; q < b.partCount(); ++q) together.push_back({p, q});
    }
    return together;
}

} // namespace

// Пары частей тел i и j — в порядке partPairs. reach — путь сближения простых тел (approachReach); у пары
// частей он свой, по границам скорости точек этих частей.
StepArray<ContactPair> PairFinder::between(int i, int j, Real h, Real reach) const {
    const Body& a = m_bodies[i];
    const Body& b = m_bodies[j];
    StepArray<ContactPair> found;
    const auto examine = [&](const Body& partA, const Body& partB, int p, int q, Real partReach) {
        const std::optional<ContactPair> pair = examinePairWithin(partA, partB, partReach, boundary);
        if (!pair) return;
        ContactPair& last = found.emplace_back(*pair);
        last.a = i;
        last.b = j;
        last.partA = p;
        last.partB = q;
    };
    if (!a.parts && !b.parts) {
        examine(a, b, 0, 0, reach);
        return found;
    }
    // Пары частей идут по возрастанию p, поэтому скорость части A берётся раз на свои пары.
    PartCursor cursorA(a);
    PartCursor cursorB(b);
    Real speedA = 0;
    int taken = -1;
    for (const auto& [p, q] : partPairs(a, b, m_gravity, h)) {
        const Body& partA = cursorA.at(p);
        if (p != taken) {
            speedA = maxPointSpeed(partA) + forcedSpeedGain(partA, h);
            taken = p;
        }
        const Body& partB = cursorB.at(q);
        if (!partA.shape || !partB.shape || (partA.isStatic() && partB.isStatic())) continue;
        const Real speedB = maxPointSpeed(partB) + forcedSpeedGain(partB, h);
        examine(partA, partB, p, q, approachReach(speedA, speedB, m_gravity, h));
    }
    return found;
}

// Наибольшая скорость точки считается раз на тело, а не на каждую его пару. Кандидатов отбирает
// дерево, в одном потоке; проверка каждой пары тел — отдельное задание пула (WorkerPool). Ответы
// склеиваются в порядке кандидатов, поэтому от числа потоков список не зависит. Сцену меньше
// kParallelParts частей дешевле проверить в одном потоке, чем будить остальные.
std::vector<ContactPair> PairFinder::pairs(Real h) const {
    constexpr int kParallelParts = 64;
    // заданий пула на поток: пара составных тел бывает в сотни раз дороже соседней
    constexpr size_t kTasksPerThread = 8;
    const StepArray<Real> fastest = speedsOf(m_bodies, h);
    int parts = 0;
    for (const Body& body : m_bodies) parts += body.shape ? body.partCount() : 0;

    const StepArray<std::pair<int, int>> candidates = this->candidates(h, fastest);
    StepArray<StepArray<ContactPair>> found(candidates.size());
    const auto examine = [&](size_t k) {
        const auto [i, j] = candidates[k];
        found[k] = between(i, j, h, approachReach(fastest[i], fastest[j], m_gravity, h));
    };
    if (parts >= kParallelParts) {
        const size_t tasks = kTasksPerThread * size_t(WorkerPool::shared().threads());
        const size_t chunk = std::max<size_t>(1, candidates.size() / tasks);
        WorkerPool::shared().run((candidates.size() + chunk - 1) / chunk, [&](size_t c) {
            for (size_t k = c * chunk; k < std::min(candidates.size(), (c + 1) * chunk); ++k) examine(k);
        });
    } else {
        for (size_t k = 0; k < candidates.size(); ++k) examine(k);
    }

    size_t total = 0;
    for (const StepArray<ContactPair>& some : found) total += some.size();
    std::vector<ContactPair> pairs; // ответ уходит наружу и живёт дольше шага: он в куче, одним куском
    pairs.reserve(total);
    for (const StepArray<ContactPair>& some : found) pairs.insert(pairs.end(), some.begin(), some.end());
    return pairs;
}

std::vector<ContactPair> PairFinder::pairs(Real h, const JointSet& joints) const {
    std::vector<ContactPair> pairs = this->pairs(h);
    const auto jointed = [&](const ContactPair& pair) {
        for (const Joint& joint : joints)
            if (!joint.collides() &&
                ((joint.a == pair.a && joint.b == pair.b) || (joint.a == pair.b && joint.b == pair.a)))
                return true;
        return false;
    };
    pairs.erase(std::remove_if(pairs.begin(), pairs.end(), jointed), pairs.end());
    return pairs;
}

} // namespace kp
