// Поиск касаний шага M, как b3Collide у Box3D, но каждый кадр заново: допуска, при котором прежние точки «ещё годятся», нет. Соседи из
// дерева (Neighbours) идут по возрастанию ключей, касания прошлого кадра — тоже, и прежняя запись пары находится рядом: от неё — импульсы и
// выбор точек. Участки по 64 соседа считаются параллельно и склеиваются по порядку: ответ от числа потоков не зависит.

#include "../contact/CarriedLoad.h"
#include "../contact/ContactPoints.h"
#include "../threads/ColorPass.h"
#include "BoxPatch.h"
#include "FacetPatch.h"
#include <dynamics/box_step/ShapePairs.h>

#include <algorithm>
#include <cstring>
#ifdef __SSE2__
#include <emmintrin.h>
#endif

namespace kp {
namespace {

using namespace boxstep;

using Quad = float __attribute__((vector_size(16)));
inline Quad quad(const float (&from)[4]) { Quad to; std::memcpy(&to, from, sizeof to); return to; }
inline bool anyLane(decltype(Quad{} < Quad{}) mask)
{
#ifdef __SSE2__
    return _mm_movemask_ps(_mm_castsi128_ps(__m128i(mask))) != 0;
#else
    return (mask[0] | mask[1] | mask[2] | mask[3]) != 0;
#endif
}

// Рамки врозь весь кадр: вдоль оси мира пара сходится не дальше, чем велит PairMotion::needed, — на половину своего пути и половину
// его части навстречу (теорема о разделяющей оси). Корень нужен редко: длину пути зажимают сумма и наибольшая из его частей.
template<class Reach> bool apart(const Reach& a, const Reach& b)
{
    const Quad between = quad(b.centre) - quad(a.centre), move = quad(b.shift) - quad(a.shift), zero{};
    const auto back = between < zero;
    const Quad gap = 2 * ((back ? -between : between) - (quad(a.half) + quad(b.half))) - (back ? move : -move), size = move < zero ? -move : move;
    const float most = size[0] + size[1] + size[2];
    if (anyLane(gap > Quad{most, most, most, most})) return true;
    if (!anyLane(gap > zero)) return false;
    const float square = size[0] * size[0] + size[1] * size[1] + size[2] * size[2], path = rootOf(square);
    return anyLane(gap > Quad{path, path, path, path});
}

std::vector<std::pair<int, int>> jointedPairs(const JointSet& joints)
{
    std::vector<std::pair<int, int>> pairs;
    for (const Joint& joint : joints)
        if (!joint.collides()) pairs.emplace_back(std::min(joint.a, joint.b), std::max(joint.a, joint.b));
    std::sort(pairs.begin(), pairs.end());
    return pairs;
}

// Обход по ключу пары идёт по кругу стенок составного тела, и проход с одной итерацией копит перекос: вложенное ведро проваливалось в
// 5 случаях из 20. Поэтому место касания в проходе — вразброс, по ключу.
std::uint32_t scattered(const EntryKey& key)
{
    std::uint64_t hash = 0;
    for (int part : key) {
        hash = (hash ^ std::uint32_t(part)) * 0x9E3779B97F4A7C15ull;
        hash ^= hash >> 29;
    }
    return std::uint32_t(hash >> 32);
}

ContactEdge edgeOf(const Contact& contact, const ContactEdge* before, bool kept)
{
    ContactEdge edge;
    edge.a = contact.a(), edge.b = contact.b(), edge.scatter = scattered(contact.key), edge.points = contact.count;
    edge.dynamicA = contact.dynamicA, edge.dynamicB = contact.dynamicB, edge.kept = kept, edge.passed = before && before->passed;
    const std::array<float, 4>& load = contact.load.normal;
    edge.pressed = load[0] + load[1] + load[2] + load[3] > 0, edge.bounces = contact.restitution > 0;
    return edge;
}

} // namespace

struct ShapePairSearch::Search {
    ShapePairSearch& shapes;
    const std::vector<Body>& bodies;
    const Touching& last;
    const Rules& rules;
    ColorPass round;

    struct Block {
        RawArray<Contact> contacts;
        StepArray<ContactEdge> edges;
        size_t cursor = kNoPlace;    // место среди касаний прошлого кадра
        size_t slot = 0, before = 0; // место первого касания участка среди всех — нынешнее и в прошлом кадре
        bool same = true, bounce = false;
        bool inPlace() const { return same && before == slot; }
    };

    // Пара, которую прошлая проверка нашла врозь на gap, м, и сейчас врозь: любая точка сместилась относительно другого тела не дальше сдвига
    // пары и поворотов, а путь за кадр — ещё не дальше |shift| и поворотов.
    bool distant(const Neighbour& pair) const
    {
        const size_t p = size_t(pair.partA), q = size_t(pair.partB);
        const Reach &a = shapes.m_reach[p], &b = shapes.m_reach[q];
        const Real turned = shapes.m_spun[p] + shapes.m_spun[q] + (a.half[3] + b.half[3]);
        if (!(turned < pair.spare)) return false;
        const Quad moved = quad(b.centre) - quad(a.centre) - Quad{pair.between[0], pair.between[1], pair.between[2], 0}, move = quad(b.shift) - quad(a.shift);
        const auto length = [](Quad v) { return rootOf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); };
        return length(moved) + length(move) + turned < pair.spare;
    }
    void remember(Neighbour& pair, Real gap) const
    {
        const size_t p = size_t(pair.partA), q = size_t(pair.partB);
        const Reach &a = shapes.m_reach[p], &b = shapes.m_reach[q];
        for (int k = 0; k < 3; ++k) pair.between[k] = b.centre[k] - a.centre[k];
        pair.spare = gap - (kSpeculation + kContactDistance) + shapes.m_spun[p] + shapes.m_spun[q];
    }

    // Соседи участка, чьи рамки сойдутся за кадр: без ветвей — угадать исход нельзя.
    StepArray<size_t> meeting(Neighbours::Range pairs) const
    {
        StepArray<size_t> near(pairs.size());
        size_t count = 0;
        for (size_t i = 0; i < pairs.size(); ++i) {
            const Neighbour& pair = pairs.begin[i];
            near[count] = i, count += !apart(shapes.m_reach[size_t(pair.partA)], shapes.m_reach[size_t(pair.partB)]) && !distant(pair);
        }
        near.resize(count);
        return near;
    }

    bool allowed(const Neighbour& pair) const
    {
        const Traits &a = shapes.m_traits[size_t(pair.partA)], &b = shapes.m_traits[size_t(pair.partB)];
        if ((a.still && b.still) || !touches(a.filter, b.filter)) return false;
        const auto& jointed = shapes.m_jointed;
        return jointed.empty() || !std::binary_search(jointed.begin(), jointed.end(), std::make_pair(pair.key[0], pair.key[1]));
    }

    // Касание пары в прошлом кадре или nullptr; cursor идёт по last вместе с парами. С другой формой это другое касание.
    const Contact* lastOf(const EntryKey& key, size_t& cursor) const
    {
        const ContactArray& contacts = last.contacts;
        if (cursor == kNoPlace) seekEntry(contacts, key, &cursor, [](const Contact& c, const EntryKey& k) { return earlierKey(c.key, k); });
        else while (cursor < contacts.size() && earlierKey(contacts[cursor].key, key)) ++cursor;
        const bool found = cursor < contacts.size() && sameKey(contacts[cursor].key, key);
        return found && !shapes.m_reshaped[size_t(key[0])] && !shapes.m_reshaped[size_t(key[1])] ? &contacts[cursor] : nullptr;
    }

    // Точный расчёт касания двух форм.
    bool touchShapes(Neighbour& pair, const Within& within, const Contact* before, Contact& contact) const
    {
        const Body &a = shapes.m_proxies[size_t(pair.partA)], &b = shapes.m_proxies[size_t(pair.partB)];
        if (const Real gap = sphereGap(a, b); gap > within.margin) return within.far = gap, false;
        const Real band = within.margin - kContactDistance;
        FarBound bound;
        auto found = examineIncidentPair(a, b, band, rules.boundary, &bound, band, &pair.axis, &pair.simplex, within.motion);
        if (!found) return within.far = bound.distance, false;
        found->a = pair.key[0], found->b = pair.key[1], found->partA = pair.key[2], found->partB = pair.key[3];
        takePatch(contact, *found, bodies, before);
        return contact.count > 0;
    }

    // Точки касания пары за этот кадр; false — их нет. Упреждение — kSpeculation и сближение пары за кадр: тело быстрее kSpeculation за
    // кадр иначе входило в опору без площадки. Быстрому телу против неподвижного — только kSpeculation: его ведёт проверка пути, а
    // дальняя площадка дала бы удар в воздухе. Против подвижного проверки пути нет: в падающем столбике куб входил в остановленный под
    // ним куб.
    bool touch(Neighbour& pair, const Contact* before, Contact& contact) const
    {
        const PlacedPart &a = shapes.m_parts[size_t(pair.partA)], &b = shapes.m_parts[size_t(pair.partB)];
        const PairMotion motion{b.shift - a.shift, a.turn + b.turn, kSpeculation};
        const bool swept = (a.fast && b.fixed) || (b.fast && a.fixed);
        const Real band = kSpeculation + (swept ? Real(0) : motion.shift.length() + motion.turn);
        Real far = 0; // м: на столько тела разошлись
        const Within within{band + kContactDistance, swept ? nullptr : &motion, far};
        contact.key = pair.key;
        if (a.isBox() && b.isBox()) {
            if (!collideBoxes(a, b, within, before, contact)) return remember(pair, far), false;
            contact.pinnedA = contact.pinnedB = true;
        } else {
            const PartCore &coreA = shapes.m_extent[size_t(pair.partA)].core, &coreB = shapes.m_extent[size_t(pair.partB)].core;
            const Meeting met = coreA.facet || coreB.facet ? collideOnFacet(a, coreA, b, coreB, within, rules.boundary, before, pair.simplex, contact)
                                                           : collideRound(a, coreA, b, coreB, within, before, pair.simplex, contact);
            if (met == Meeting::apart || (met == Meeting::unknown && !touchShapes(pair, within, before, contact))) return remember(pair, far), false;
        }
        return true;
    }

    void inherit(const Contact& before, Contact& contact) const
    {
        const int a = contact.a(), b = contact.b();
        inheritLoad(contact, before, {shapes.m_turned[size_t(a)], shapes.m_turned[size_t(b)], shapes.origin(b) - shapes.origin(a)});
    }

    // Трение — среднее геометрическое, упругость — большая из двух, как у Box3D.
    void setMaterial(const Neighbour& pair, Contact& contact) const
    {
        const Traits &a = shapes.m_traits[size_t(pair.partA)], &b = shapes.m_traits[size_t(pair.partB)];
        contact.friction = rootOf(a.friction * b.friction), contact.restitution = std::max(a.restitution, b.restitution);
        contact.dynamicA = !a.still, contact.dynamicB = !b.still;
    }

    // Касание стоит на том же месте среди прочих, что в прошлом кадре, и те же тела в нём подвижны.
    void compare(const ContactEdge& edge, const ContactEdge* before, size_t index, Block& block) const
    {
        const size_t first = before ? size_t(before - last.edges.data()) - index : 0;
        if (index == 0) block.before = first;
        block.same &= before && first == block.before && edge.dynamicA == before->dynamicA && edge.dynamicB == before->dynamicB;
    }

    template<class Contacts, class Edges> void scan(Neighbours::Range pairs, Contacts& contacts, Edges& edges, Block& block) const
    {
        const bool sameRules = shapes.m_jointed == shapes.m_wereJointed;
        const auto near = meeting(pairs);
        for (const size_t i : near) {
            Neighbour& pair = pairs.begin[i];
            if (!allowed(pair)) continue;
            const Contact* before = lastOf(pair.key, block.cursor);
            // Вход расчёта прежний до бита — прежний и ответ.
            const bool same = sameRules && shapes.m_same[size_t(pair.key[0])] && shapes.m_same[size_t(pair.key[1])];
            if (same && !before) continue;
            const size_t index = contacts.size();
            Contact& contact = contacts.emplace_back();
            if (same) contact = *before;
            else if (!touch(pair, before, contact)) {
                contacts.pop_back();
                continue;
            }
            setMaterial(pair, contact);
            if (before && !same) inherit(*before, contact);
            block.bounce |= contact.restitution > 0;
            const ContactEdge* edge = before ? &last.edges[size_t(before - last.contacts.begin())] : nullptr;
            edges.push_back(edgeOf(contact, edge, same));
            compare(edges.back(), edge, index, block);
        }
    }

    Found merge(StepArray<Block>& blocks, Touching& now) const
    {
        Found found;
        size_t count = 0;
        for (Block& block : blocks) {
            block.slot = count, count += block.contacts.size();
            found.bounce |= block.bounce, found.sameTopology &= block.contacts.empty() || block.inPlace();
        }
        now.contacts.resize(count), now.edges.resize(count);
        const auto place = [&](size_t i) {
            const Block& block = blocks[i];
            if (block.edges.empty()) return;
            std::memcpy(static_cast<void*>(now.contacts.begin() + block.slot), block.contacts.begin(), block.contacts.size() * sizeof(Contact));
            std::copy(block.edges.begin(), block.edges.end(), now.edges.begin() + std::ptrdiff_t(block.slot));
        };
        if (count >= kParallelContacts) round.jobs(FrameStage::merge, blocks.size(), place);
        else for (size_t i = 0; i < blocks.size(); ++i) place(i);
        return found;
    }

    Found run(Touching& now) const
    {
        StepArray<Block> blocks;
        Found found;
        if (!round.task || !pooled(shapes.m_neighbours.size(), kParallelPairs)) {
            shapes.m_tree.rebuild();
            now.contacts.clear(), now.contacts.reserve(last.contacts.size() + last.contacts.size() / 8), now.edges.clear();
            const StepArray<Neighbours::Range> ranges = shapes.m_neighbours.ranges(kNoPlace);
            Block& block = blocks.emplace_back();
            block.cursor = 0;
            for (const Neighbours::Range& range : ranges) scan(range, now.contacts, now.edges, block);
            found.sameTopology = now.edges.empty() || block.inPlace(), found.bounce = block.bounce;
        } else {
            const StepArray<Neighbours::Range> ranges = shapes.m_neighbours.ranges(64);
            blocks.resize(ranges.size());
            const size_t rebuild = shapes.m_tree.stale();
            round.jobs(FrameStage::search, blocks.size() + rebuild, [&](size_t job) {
                if (rebuild && job == 0) return shapes.m_tree.rebuild();
                const size_t i = job - rebuild;
                blocks[i].contacts.reserve(ranges[i].size()), blocks[i].edges.reserve(ranges[i].size());
                scan(ranges[i], blocks[i].contacts, blocks[i].edges, blocks[i]);
            });
            found = merge(blocks, now);
        }
        found.sameTopology &= now.edges.size() == last.edges.size();
        return found;
    }
};

ShapePairSearch::Found ShapePairSearch::collect(const std::vector<Body>& bodies, const BodyStates& states, const JointSet& joints, const Rules& rules,
                                                const Touching& last, Touching& now, SolverTask* task)
{
    updateShapes(bodies, states, rules.dt, task);
    m_neighbours.update(m_tree, {m_owners, m_firstPart, m_compound}, task);
    m_wereJointed.swap(m_jointed);
    m_jointed = jointedPairs(joints);
    return Search{*this, bodies, last, rules, {task}}.run(now);
}

} // namespace kp
