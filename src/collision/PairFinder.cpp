#include <math/StepMemory.h>
#include <collision/PairFinder.h>
#include <collision/broadphase/ReachBounds.h>

#include <math/WorkerPool.h>

#include <algorithm>
#include <limits>
#include <utility>

namespace kp {
namespace {

// Полугабариты формы, повёрнутой на turn, вдоль осей, в которые turn переводит: повёрнутый брусок ядра (coreExtents) плюс
// скругление. Он охватывает форму, поэтому всё, что отсекает построенный по нему брусок, отвергла бы и узкая фаза.
Vector3 halfExtents(const ConvexShape& shape, const Quaternion& turn) {
    const Vector3 e = shape.coreExtents(), x = turn.rotate({1, 0, 0}), y = turn.rotate({0, 1, 0}), z = turn.rotate({0, 0, 1});
    const auto along = [&](Real a, Real b, Real c) { return abs(a) * e.x + abs(b) * e.y + abs(c) * e.z + shape.radius; };
    return {along(x.x, y.x, z.x), along(x.y, y.y, z.y), along(x.z, y.z, z.z)};
}

// Брусок досягаемости тела (reachBoundsOf): если бруски двух тел не пересеклись, examinePair такую пару отверг
// бы. fastest — maxPointSpeed тела. У составного тела — общая часть бруска охватывающего шара и объединения брусков частей
// (halfExtents): шар пола 4 × 4 м (радиус 2,8 м) захватывал всю сцену, шар стойки — всё вокруг неё.
Bounds reachBounds(const Body& body, Real fastest, Vector3 gravity, Real h, Real slack) {
    const ConvexShape& shape = *body.shape;
    const Bounds whole = reachBoundsOf(body.position, body.pose().orientation, shape.radius, [&](Vector3 d) { return shape.support(d); }, fastest,
                                       gravity, h, kContactDistance, slack);
    if (!body.parts) return whole;
    const Real reach = (fastest + gravity.length() * h) * h + kContactDistance + slack, far = std::numeric_limits<Real>::infinity();
    Bounds parts{{far, far, far}, {-far, -far, -far}};
    for (const Body::Part& part : *body.parts) {
        const Vector3 centre = body.position + body.orientation.rotate(part.placement.position);
        const Vector3 half = halfExtents(*part.shape, body.orientation * part.placement.orientation) + Vector3{reach, reach, reach};
        parts = enclosing(parts, {centre - half, centre + half});
    }
    return {{std::max(whole.lower.x, parts.lower.x), std::max(whole.lower.y, parts.lower.y), std::max(whole.lower.z, parts.lower.z)},
            {std::min(whole.upper.x, parts.upper.x), std::min(whole.upper.y, parts.upper.y), std::min(whole.upper.z, parts.upper.z)}};
}

// Наибольшая скорость точки каждого тела за время h: нынешняя (maxPointSpeed) и прибавка от приложенных
// к телу силы и момента (forcedSpeedGain).
StepArray<Real> speedsOf(const std::vector<Body>& bodies, Real h) {
    StepArray<Real> fastest(bodies.size());
    for (size_t i = 0; i < bodies.size(); ++i) fastest[i] = maxPointSpeed(bodies[i]) + forcedSpeedGain(bodies[i], h);
    return fastest;
}

// Лист дерева охватывает досягаемость тела за h. Тела без формы пропускаются.
DynamicTree reachTree(const std::vector<Body>& bodies, const StepArray<Real>& fastest, Vector3 gravity, Real h, Real slack) {
    DynamicTree tree;
    tree.reserve(int(bodies.size()));
    for (size_t i = 0; i < bodies.size(); ++i)
        if (bodies[i].shape) tree.insert(reachBounds(bodies[i], fastest[i], gravity, h, slack), int(i));
    return tree;
}

} // namespace

DynamicTree PairFinder::tree(Real h) const { return reachTree(m_bodies, speedsOf(m_bodies, h), m_gravity, h, 0); }

// Кандидаты — пары тел, чьи бруски досягаемости за время h пересеклись и которых не исключил фильтр (Body::filter) и отбор involving;
// отбирает их дерево брусков — постоянное (CandidateMemory), если оно есть, иначе построенное заново. Идут по
// возрастанию номеров: порядок пар не должен зависеть от формы дерева.
StepArray<std::pair<int, int>> PairFinder::candidates(Real h, const StepArray<Real>& fastest) const {
    StepArray<std::pair<int, int>> candidates;
    // Пара двух тел без массы контакта не даёт (examinePairWithin) — её не проверяют: стоящая пирамида из 385 спящих
    // кубов без этого тратила на такие пары 1,45 мс за кадр, у Box3D спящие стоят микросекунды.
    const auto keep = [&](int a, int b) {
        const bool massless = m_bodies[size_t(a)].isStatic() && m_bodies[size_t(b)].isStatic();
        const bool wanted = !massless && (!involving || (*involving)[size_t(a)] || (*involving)[size_t(b)]);
        if (wanted && touches(m_bodies[size_t(a)].filter, m_bodies[size_t(b)].filter)) candidates.emplace_back(std::min(a, b), std::max(a, b));
    };
    if (remembered) {
        StepArray<Real> path(m_bodies.size());
        const Real gravitySpeed = m_gravity.length() * h;
        for (size_t i = 0; i < path.size(); ++i) path[i] = (fastest[i] + gravitySpeed) * h + kContactDistance;
        const auto fat = [&](int i, Real slack) { return reachBounds(m_bodies[size_t(i)], fastest[size_t(i)], m_gravity, h, slack); };
        for (const auto& [a, b] : remembered->update(m_bodies, path, fat)) keep(a, b);
        return candidates;
    }
    reachTree(m_bodies, fastest, m_gravity, h, 0).queryPairs(keep);
    std::sort(candidates.begin(), candidates.end());
    return candidates;
}

namespace {

// Части составного тела по очереди как тела (Body::part), без счёта ссылок: копия Body::part трогает три shared_ptr — восемь
// атомарных операций, а на пару тел приходятся десятки пар частей и сотни тысяч за кадр. Заготовка части берётся один раз и без
// указателей тела (Body::bare), форма части — указатель без владения (она живёт в parts тела, пока живо тело). at(i) годится до
// следующего at; у простого тела — оно само, без заготовки.
class PartCursor {
public:
    explicit PartCursor(const Body& whole) : m_whole(whole), m_part(whole.parts ? whole.bare() : Body()) {}
    const Body& at(int index) {
        if (!m_whole.parts) return m_whole;
        const Body::Part& part = (*m_whole.parts)[size_t(index)];
        m_part.shape = std::shared_ptr<const ConvexShape>(std::shared_ptr<const ConvexShape>(), part.shape.get());
        m_part.placement = part.placement, m_part.placed = true;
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
        const Real fastest = treed.linearVelocity().length() + treed.angularMomentum.length() * std::max({inverse.x, inverse.y, inverse.z}) * treed.shape->boundingRadius() + forcedSpeedGain(treed, h);
        PartCursor parts(other);
        for (int q = 0; q < other.partCount(); ++q) {
            const Body& part = parts.at(q);
            const Vector3 centre = frameOf(treed).localPoint(part.pose().position);
            const Real reach = (fastest + maxPointSpeed(part) + forcedSpeedGain(part, h) + gravity.length() * h) * h + kContactDistance;
            // Часть — брусок в осях treed (halfExtents), не шире охватывающего шара: шар части-пола брал все части звена.
            const Vector3 box = halfExtents(*part.shape, treed.orientation.conjugate() * part.pose().orientation);
            const Real radius = part.shape->boundingRadius();
            const Vector3 grow{std::min(box.x, radius) + reach, std::min(box.y, radius) + reach, std::min(box.z, radius) + reach};
            treed.partTree->query({centre - grow, centre + grow}, [&](int p) { together.push_back(a.partTree ? std::make_pair(p, q) : std::make_pair(q, p)); });
        }
        std::sort(together.begin(), together.end());
    } else {
        for (int p = 0; p < a.partCount(); ++p)
            for (int q = 0; q < b.partCount(); ++q) together.push_back({p, q});
    }
    return together;
}

} // namespace

bool PairFinder::listed(int i, int j, int partA, int partB) const { return known && std::binary_search(known->begin(), known->end(), Key{i, j, partA, partB}); }

// Пара, которую память разделённых (SeparationMemory) ещё считает далёкой: её запись остаётся, а искать пару незачем.
// Пара с далёкими охватывающими шарами отвергается и так, записи ей не нужны.
bool PairFinder::keptApart(const Body& a, const Body& b, const Key& key, Real reach, Found& found) const {
    if (!found.far || !a.shape || !b.shape) return false;
    const Real farther = reach + kContactDistance, gap = sphereGap(a, b);
    if (gap > farther) return found.farness(gap - farther), true;
    Real margin = 0;
    const SeparationMemory::Entry* held = memory->separation.holding(key, a, b, farther, &found.far->apartAt, found.far->fresh, &margin);
    if (!held) return false;
    found.far->apart.push_back(held), found.farness(margin);
    return true;
}

// Пара частей: запись памяти, если она ещё годится (площадку по ней построит сборка списка), иначе поиск; найденная далёкой пишется в
// память разделённых. a и b — части (Body::part).
void PairFinder::part(const Body& a, const Body& b, const Key& key, Real reach, Found& found) const {
    if (listed(key[0], key[1], key[2], key[3])) return;
    if (found.far) found.far->reachLeast = std::min(found.far->reachLeast, reach);
    const ManifoldMemory::Entry* carried = memory && found.manifolds ? memory->valid(key, a, b, reach, &found.manifoldAt) : nullptr;
    if (!carried && keptApart(a, b, key, reach, found)) return;
    FarBound separated;
    std::ptrdiff_t fresh = -1;
    if (const std::optional<ContactPair> pair = carried ? std::nullopt : examinePairWithin(a, b, reach, boundary, &separated)) {
        ContactPair& last = found.examined.emplace_back(*pair);
        last.a = key[0], last.b = key[1], last.partA = key[2], last.partB = key[3];
        if (const std::optional<ManifoldMemory::Entry> entry = memory ? ManifoldMemory::entryOf(last, a, b) : std::nullopt) fresh = std::ptrdiff_t(found.fresh.size()), found.fresh.push_back(*entry);
    } else if (!carried) {
        found.farness(separated.distance > 0 ? separated.distance - (reach + kContactDistance) : Real(-1)); // без границы расстояния пара тихой не считается
        if (separated.distance > 0 && found.far) {
            found.far->fresh.push_back(memory->separation.entryOf(key, a, b, separated));
            found.far->apart.push_back(&found.far->fresh.back());
        }
        return;
    }
    if (found.far) found.far->live = true;
    found.pairs.push_back({key[2], key[3], reach, carried, carried ? -1 : std::ptrdiff_t(found.examined.size()) - 1, fresh});
}

// Пары частей тел i и j — в порядке partPairs. reach — путь сближения простых тел (approachReach); у пары
// частей он свой, по границам скорости точек этих частей.
PairFinder::Found PairFinder::between(int i, int j, Real h, Real reach, Far* far, size_t& at) const {
    const Body &a = m_bodies[size_t(i)], &b = m_bodies[size_t(j)];
    Found found;
    found.far = far, found.manifoldAt = at;
    if (!a.parts && !b.parts) {
        if (far) far->fresh.reserve(1);
        part(a, b, {i, j, 0, 0}, reach, found), at = found.manifoldAt;
        return found;
    }
    found.manifolds = !memory || memory->has(i, j, &found.manifoldAt);
    at = found.manifoldAt;
    // Пары частей идут по возрастанию p, поэтому скорость части A берётся раз на свои пары.
    PartCursor cursorA(a), cursorB(b);
    Real speedA = 0;
    int taken = -1;
    StepArray<QuietPairs::Part> together = partPairs(a, b, m_gravity, h);
    if (quietHolds(i, j, a, b, together, h, found)) return found;
    if (far) far->fresh.reserve(together.size()); // у пары частей не больше одной новой записи: указатели на них не сдвигаются
    for (const auto& [p, q] : together) {
        const Body& partA = cursorA.at(p);
        if (p != taken) speedA = maxPointSpeed(partA) + forcedSpeedGain(partA, h), taken = p;
        const Body& partB = cursorB.at(q);
        if (!partA.shape || !partB.shape || (partA.isStatic() && partB.isStatic())) continue;
        part(partA, partB, {i, j, p, q}, approachReach(speedA, maxPointSpeed(partB) + forcedSpeedGain(partB, h), m_gravity, h), found);
    }
    quietRemember(i, j, a, b, together, found);
    at = found.manifoldAt;
    return found;
}

namespace {

// Верхняя граница скорости любой точки любой части тела: как maxPointSpeed части (placed — без оценки по главным осям), но с радиусом тела
// целиком, который не меньше радиуса любой части (CompoundBodyBuilder: радиус шара — наибольший из радиусов частей).
Real partSpeedBound(const Body& body, Real h) {
    if (body.isStatic()) return maxPointSpeed(body) + forcedSpeedGain(body, h);
    const Vector3 inverse = body.mass.inverseInertia;
    return body.linearVelocity().length() + body.angularMomentum.length() * std::max({inverse.x, inverse.y, inverse.z}) * body.boundingRadius() + forcedSpeedGain(body, h);
}

} // namespace

bool PairFinder::quietHolds(int i, int j, const Body& a, const Body& b, const StepArray<QuietPairs::Part>& together, Real h, Found& found) const {
    if (!found.far) return false;
    const QuietPairs::Entry* quiet = memory->quiet.find(i, j, a, b);
    if (!quiet) return false;
    const QuietPairs::Part* parts = memory->quiet.partsOf(*quiet);
    if (!std::includes(parts, parts + quiet->count, together.begin(), together.end())) return false;
    if (!QuietPairs::holds(*quiet, a, b, approachReach(partSpeedBound(a, h), partSpeedBound(b, h), m_gravity, h))) return false;
    Far& far = *found.far;
    far.quietHeld = quiet, far.quietParts = parts, far.quietCount = quiet->count;
    const auto [first, last] = memory->separation.range(i, j);
    far.apart.reserve(size_t(last - first));
    for (const SeparationMemory::Entry* entry = first; entry != last; ++entry) far.apart.push_back(entry);
    return true;
}

void PairFinder::quietRemember(int i, int j, const Body& a, const Body& b, StepArray<QuietPairs::Part>& together, Found& found) const {
    Far* far = found.far;
    if (!far || far->live || together.empty() || !(far->slack > 0) || far->slack == std::numeric_limits<Real>::infinity()) return;
    far->quiet.push_back(QuietPairs::entryOf(i, j, a, b, far->slack, far->reachLeast));
    far->quietOwn = std::move(together);
    far->quietParts = far->quietOwn.data(), far->quietCount = far->quietOwn.size();
}

void PairFinder::rememberQuiet(const StepArray<Far>& far) const {
    StepArray<QuietPairs::Kept> kept;
    for (const Far& some : far)
        if (const QuietPairs::Entry* entry = some.quietHeld ? some.quietHeld : some.quiet.empty() ? nullptr : &some.quiet.front()) kept.push_back({entry, some.quietParts, some.quietCount});
    memory->quiet.replace(kept);
}

// Наибольшая скорость точки считается раз на тело, а не на каждую его пару. Кандидатов отбирает
// дерево, в одном потоке; проверка каждой пары тел — отдельное задание пула (WorkerPool). Ответы
// склеиваются в порядке кандидатов, поэтому от числа потоков список не зависит. Сцену меньше
// kParallelParts частей дешевле проверить в одном потоке, чем будить остальные.
std::vector<ContactPair> PairFinder::pairs(Real h) const {
    std::vector<ContactPair> pairs; // ответ уходит наружу и живёт дольше шага: он в куче, одним куском
    collect(h, pairs);
    return pairs;
}

void PairFinder::rememberApart(const StepArray<Far>& far) const {
    StepArray<const SeparationMemory::Entry*> next;
    size_t total = 0;
    for (const Far& some : far) total += some.apart.size();
    next.reserve(total);
    for (const Far& some : far) next.insert(next.end(), some.apart.begin(), some.apart.end());
    memory->separation.replace(next);
}

namespace {

// range(first, last) по кускам [0, count) длиной chunk подряд. pooled — кусок идёт заданием пула (WorkerPool); каждый пишет только
// в свои места, поэтому ответ от числа потоков не зависит.
template <class Range> void inChunks(size_t count, size_t chunk, bool pooled, const Range& range) {
    const size_t chunks = (count + chunk - 1) / chunk;
    const auto one = [&](size_t c) { range(c * chunk, std::min(count, (c + 1) * chunk)); };
    if (pooled) WorkerPool::shared().run(chunks, one);
    else for (size_t c = 0; c < chunks; ++c) one(c);
}

} // namespace

void PairFinder::collect(Real h, std::vector<ContactPair>& pairs) const {
    constexpr int kParallelParts = 64;
    constexpr size_t kTasksPerThread = 8; // заданий пула на поток: пара составных тел бывает в сотни раз дороже соседней
    const StepArray<Real> fastest = speedsOf(m_bodies, h);
    int parts = 0;
    bool compound = false;
    for (const Body& body : m_bodies) parts += body.shape ? body.partCount() : 0, compound = compound || (body.shape && body.parts);
    if (memory && !known) memory->trackFar(compound);
    const StepArray<std::pair<int, int>> candidates = this->candidates(h, fastest);
    StepArray<Found> found(candidates.size());
    StepArray<Far> far(memory && !known && compound ? candidates.size() : 0); // память далёких пар ведётся, только пока в мире есть составные тела
    const size_t chunk = std::max<size_t>(1, candidates.size() / (kTasksPerThread * size_t(WorkerPool::shared().threads())));
    inChunks(candidates.size(), chunk, parts >= kParallelParts, [&](size_t first, size_t last) {
        size_t at = kNoPlace; // место в памяти площадок переходит от кандидата к следующему: они идут по возрастанию, как записи
        for (size_t k = first; k < last; ++k) {
            const auto [i, j] = candidates[k];
            found[k] = between(i, j, h, approachReach(fastest[size_t(i)], fastest[size_t(j)], m_gravity, h), far.empty() ? nullptr : &far[k], at);
        }
    });
    assemble(candidates, found, pairs);
    if (memory && !known && compound) rememberApart(far), rememberQuiet(far);
}

// Кандидат пишет свои пары на свои места списка; прежние пары списка перезаписываются целиком. Площадка перенесённой пары строится
// здесь же, на месте, по позам частей: в покое так идут все пары постройки, и список собирается без копий пар.
void PairFinder::assemble(const StepArray<std::pair<int, int>>& candidates, const StepArray<Found>& found, std::vector<ContactPair>& pairs) const {
    constexpr size_t kChunk = 32, kParallel = 256; // кандидатов на задание пула и с какого их числа будить пул
    size_t total = 0;
    StepArray<size_t> first(found.size());        // место первой пары кандидата в списке
    StepArray<const ManifoldMemory::Entry*> kept; // кандидаты идут по возрастанию тел, пары частей внутри — тоже
    kept.reserve(memory ? found.size() : 0);
    for (size_t k = 0; k < found.size(); ++k) {
        first[k] = total, total += found[k].pairs.size();
        for (const Found::Pair& one : found[k].pairs)
            if (one.carried || one.fresh >= 0) kept.push_back(one.carried ? one.carried : &found[k].fresh[size_t(one.fresh)]);
    }
    pairs.resize(total);
    inChunks(found.size(), kChunk, found.size() >= kParallel, [&](size_t from, size_t to) {
        for (size_t k = from; k < to; ++k) {
            const auto [i, j] = candidates[k];
            for (size_t n = 0; n < found[k].pairs.size(); ++n) {
                const Found::Pair& one = found[k].pairs[n];
                ContactPair& out = pairs[first[k] + n];
                if (!one.carried) out = found[k].examined[size_t(one.examined)];
                else ManifoldMemory::carryInto(*one.carried, m_bodies[size_t(i)].partPose(one.partA), m_bodies[size_t(j)].partPose(one.partB), one.reach, out);
                out.a = i, out.b = j, out.partA = one.partA, out.partB = one.partB;
            }
        }
    });
    if (memory) memory->replace(kept);
}

std::vector<ContactPair> PairFinder::pairs(Real h, const JointSet& joints) const {
    std::vector<ContactPair> pairs;
    collect(h, joints, pairs);
    return pairs;
}

void PairFinder::collect(Real h, const JointSet& joints, std::vector<ContactPair>& pairs) const {
    collect(h, pairs);
    const auto jointed = [&](const ContactPair& pair) {
        for (const Joint& joint : joints)
            if (!joint.collides() && ((joint.a == pair.a && joint.b == pair.b) || (joint.a == pair.b && joint.b == pair.a))) return true;
        return false;
    };
    pairs.erase(std::remove_if(pairs.begin(), pairs.end(), jointed), pairs.end());
}

} // namespace kp
