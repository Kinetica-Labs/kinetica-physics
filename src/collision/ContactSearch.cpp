// Порядок одного кадра поиска, как b3Collide у Box3D: соседи из дерева → отсев далёких пар (PairCulling) → касание
// каждой оставшейся (PairTouch) → импульсы прошлого кадра → рёбра графа.
//
// Соседи идут по возрастанию ключей, касания прошлого кадра лежат в том же порядке, поэтому прежнее касание пары
// находится рядом. Участки по 64 соседа считаются на потоках и склеиваются по порядку, и ответ не зависит от числа
// потоков.

#include "ContactSearch.hpp"

#include "InheritImpulses.hpp"
#include "PairCulling.hpp"
#include "PairTouch.hpp"
#include "threads/FrameScheduler.hpp"

#include <algorithm>
#include <cstring>

namespace kp {
namespace {

constexpr size_t kRangePairs = 64;   // соседей в одном участке: участок — задание для потока
constexpr size_t kGrowthDivisor = 8; // запас памяти под новые касания: восьмая часть прежнего числа
constexpr std::uint64_t kHashFactor = 0x9E3779B97F4A7C15ull; // 2⁶⁴ / золотое сечение: множитель хэша

// Пары тел, которым сочленение запрещает касаться, по возрастанию номеров.
std::vector<std::pair<int, int>> jointedPairs(const JointSet& joints) {
    std::vector<std::pair<int, int>> pairs;
    for (const Joint& joint : joints)
        if (!joint.collides()) pairs.emplace_back(std::min(joint.a, joint.b), std::max(joint.a, joint.b));
    std::sort(pairs.begin(), pairs.end());
    return pairs;
}

// Перемешанный ключ пары: проход решателя расставляет касания по нему (ContactSchedule), а не по порядку
// самих ключей. Тот идёт по кругу стенок составного тела, и проход с одной итерацией копил бы перекос:
// вложенное ведро проваливалось.
std::uint32_t hashPairKey(const EntryKey& key) {
    std::uint64_t hash = 0;
    for (int part : key) {
        hash = (hash ^ std::uint32_t(part)) * kHashFactor;
        hash ^= hash >> 29;
    }
    return std::uint32_t(hash >> 32);
}

// Ребро графа касаний; lastEdge — ребро этой пары в прошлом кадре или nullptr.
ContactEdge edgeOf(const Contact& contact, const ContactEdge* lastEdge, bool isUnchanged) {
    ContactEdge edge;
    edge.a = contact.a();
    edge.b = contact.b();
    edge.keyHash = hashPairKey(contact.key);
    edge.pointCount = contact.pointCount;
    edge.isActiveA = contact.isDynamicA;
    edge.isActiveB = contact.isDynamicB;
    edge.isUnchanged = isUnchanged;
    edge.solvedByPasses = lastEdge && lastEdge->solvedByPasses;
    const std::array<float, 4>& impulses = contact.impulse.normal;
    edge.hadImpulse = impulses[0] + impulses[1] + impulses[2] + impulses[3] > 0;
    edge.hasRestitution = contact.restitution > 0;
    return edge;
}

} // namespace

struct ContactSearch::FrameSearch {
    PartPlacement& placement;
    Neighbours& neighbours;
    const FrameContacts& last;
    PairCulling culling;
    PairTouch touch;
    bool sameJointed; // запреты сочленений те же, что в прошлом кадре
    StageRunner runner;

    using Neighbour = Neighbours::Pair;

    // Как касания, найденные обходом, стоят относительно касаний прошлого кадра.
    struct Progress {
        size_t cursor = kNoPlace; // место среди касаний прошлого кадра, до которого дошёл обход
        size_t lastBegin = 0;     // место там первого найденного касания
        bool sameAsLast = true;   // каждое касание — прежнее, на прежнем месте относительно первого
        bool hasRestitution = false;
        // Первое касание лежит на месте begin этого кадра: стоят ли все они там же, где в прошлом.
        bool isInPlace(size_t begin) const { return sameAsLast && lastBegin == begin; }
    };
    // Куда обход пишет найденное: участок — в свою память, единственный обход малой сцены — сразу в касания кадра.
    struct Block : Progress {
        RawArray<Contact> contacts;
        StepArray<ContactEdge> edges;
        size_t begin = 0; // место первого касания участка среди касаний этого кадра
    };
    struct WholeFrame : Progress {
        ContactArray& contacts;
        EdgeArray& edges;
        explicit WholeFrame(FrameContacts& now) : contacts(now.contacts), edges(now.edges) {}
    };

    // Малая сцена идёт одним обходом, большая — участками в потоках. Заодно перестраивается дерево: касания
    // его не читают, а расписанию кадра нужны его области (ContactSchedule).
    Summary run(FrameContacts& now) const {
        const bool inParallel = runner.scheduler && shouldRunParallel(neighbours.size(), kParallelPairs);
        Summary found = inParallel ? runParallel(now) : runSerial(now);
        found.sameTopology &= now.edges.size() == last.edges.size();
        return found;
    }

    Summary runSerial(FrameContacts& now) const {
        placement.tree.rebuild();
        now.contacts.clear();
        now.contacts.reserve(last.contacts.size() + last.contacts.size() / kGrowthDivisor);
        now.edges.clear();

        WholeFrame whole(now);
        whole.cursor = 0; // обход один и идёт от начала касаний прошлого кадра
        for (const Neighbours::Range& range : neighbours.ranges(kNoPlace)) scan(range, whole);

        Summary found;
        found.sameTopology = now.edges.empty() || whole.isInPlace(0);
        found.hasRestitution = whole.hasRestitution;
        return found;
    }

    // Перестройка дерева — одно из заданий, наравне с участками.
    Summary runParallel(FrameContacts& now) const {
        const StepArray<Neighbours::Range> ranges = neighbours.ranges(kRangePairs);
        StepArray<Block> blocks(ranges.size());
        const size_t rebuildJobs = placement.tree.needsRebuild();
        runner.runJobs(FrameStage::Search, rebuildJobs + blocks.size(), [&](size_t job) {
            if (job < rebuildJobs) {
                placement.tree.rebuild();
                return;
            }
            const size_t i = job - rebuildJobs;
            blocks[i].contacts.reserve(ranges[i].size());
            blocks[i].edges.reserve(ranges[i].size());
            scan(ranges[i], blocks[i]);
        });
        return merge(blocks, now);
    }

    // Склеивает касания участков по порядку участков.
    Summary merge(StepArray<Block>& blocks, FrameContacts& now) const {
        Summary found;
        size_t total = 0;
        for (Block& block : blocks) {
            block.begin = total;
            total += block.contacts.size();
            found.hasRestitution |= block.hasRestitution;
            found.sameTopology &= block.contacts.empty() || block.isInPlace(block.begin);
        }
        now.contacts.resize(total);
        now.edges.resize(total);

        const auto copyBlock = [&](size_t i) {
            const Block& block = blocks[i];
            if (block.edges.empty()) return;
            std::memcpy(static_cast<void*>(now.contacts.begin() + block.begin), block.contacts.begin(),
                        block.contacts.size() * sizeof(Contact));
            std::copy(block.edges.begin(), block.edges.end(), now.edges.begin() + std::ptrdiff_t(block.begin));
        };
        if (total >= kParallelContacts)
            runner.runJobs(FrameStage::Merge, blocks.size(), copyBlock);
        else
            for (size_t i = 0; i < blocks.size(); ++i) copyBlock(i);
        return found;
    }

    // Дописывает в out касания соседей одного участка.
    template<class Output>
    void scan(Neighbours::Range pairs, Output& out) const {
        for (const size_t i : culling.meetingIndices(pairs)) {
            Neighbour& pair = pairs.begin[i];
            if (!culling.isAllowed(pair)) continue;

            addTouch(pair, out);
            if (Vector3 normal; touch.ballsMeet(pair, normal)) {
                touch.fillBallContact(pair, normal, out.contacts.emplace_back());
                addEdge(nullptr, false, out);
            }
        }
    }

    // Касание пары по формам; ничего не добавляет, если касания нет. Вход расчёта прежний до бита — прежним будет и
    // ответ, и касание берётся из прошлого кадра без расчёта.
    template<class Output>
    void addTouch(Neighbour& pair, Output& out) const {
        const Contact* previous = lastContact(pair.key, out.cursor);
        const bool isUnchanged = sameJointed && placement.isInputUnchanged[pair.key[0]] &&
                                 placement.isInputUnchanged[pair.key[1]];
        if (isUnchanged && !previous) return;

        Contact& contact = out.contacts.emplace_back();
        if (isUnchanged) {
            contact = *previous;
        } else if (!touch.findPoints(pair, previous, contact)) {
            out.contacts.pop_back();
            return;
        }
        touch.setMaterial(pair, contact);
        if (previous && !isUnchanged) inherit(*previous, contact);
        addEdge(previous, isUnchanged, out);
    }

    // Ребро последнего найденного касания; previous — оно же в прошлом кадре или nullptr. Заодно следит, что касание
    // стоит среди прочих там же, где в прошлом кадре, и те же тела в нём подвижны.
    template<class Output>
    void addEdge(const Contact* previous, bool isUnchanged, Output& out) const {
        const size_t index = out.contacts.size() - 1;
        const Contact& contact = out.contacts[index];
        const size_t lastIndex = previous ? size_t(previous - last.contacts.begin()) : 0;
        const ContactEdge* lastEdge = previous ? &last.edges[lastIndex] : nullptr;
        const ContactEdge edge = edgeOf(contact, lastEdge, isUnchanged);
        out.edges.push_back(edge);
        out.hasRestitution |= edge.hasRestitution;

        const size_t offset = previous ? lastIndex - index : 0;
        if (index == 0) out.lastBegin = offset;
        out.sameAsLast &= lastEdge && offset == out.lastBegin && edge.isActiveA == lastEdge->isActiveA &&
                          edge.isActiveB == lastEdge->isActiveB;
    }

    // Касание этой пары в прошлом кадре или nullptr. Пары идут по возрастанию ключей, и cursor идёт по
    // касаниям прошлого кадра вместе с ними. У пары с другой формой касание другое.
    const Contact* lastContact(const EntryKey& key, size_t& cursor) const {
        const ContactArray& contacts = last.contacts;
        if (cursor == kNoPlace) {
            seekEntry(contacts, key, &cursor,
                      [](const Contact& contact, const EntryKey& wanted) { return earlierKey(contact.key, wanted); });
        } else {
            while (cursor < contacts.size() && earlierKey(contacts[cursor].key, key)) ++cursor;
        }
        if (cursor >= contacts.size() || !sameKey(contacts[cursor].key, key)) return nullptr;
        const bool isReshaped = placement.isReshaped[key[0]] || placement.isReshaped[key[1]];
        return isReshaped ? nullptr : &contacts[cursor];
    }

    // Переносит в касание импульсы прошлого кадра: тела за кадр повернулись, и точки могли смениться.
    void inherit(const Contact& previous, Contact& contact) const {
        const int a = contact.a();
        const int b = contact.b();
        inheritImpulses(contact, previous,
                        {placement.rotationSinceLastFrame[a], placement.rotationSinceLastFrame[b],
                         placement.startPosition(b) - placement.startPosition(a)});
    }
};

ContactSearch::Summary ContactSearch::findContacts(const std::vector<Body>& bodies, const BodyStates& states,
                                                   const JointSet& joints, const Rules& rules,
                                                   const FrameContacts& last, FrameContacts& now,
                                                   FrameScheduler* task) {
    if (m_placement.place(bodies, states, rules.dt, task)) m_neighbours.clear();
    m_neighbours.update(m_placement.tree, {m_placement.owners, m_placement.firstPart, m_placement.hasCompound}, task);
    m_wereJointed.swap(m_jointed);
    m_jointed = jointedPairs(joints);
    m_isLinked.assign(joints.size() > 0 ? bodies.size() : 0, 0);
    for (const Joint& joint : joints) m_isLinked[size_t(joint.a)] = m_isLinked[size_t(joint.b)] = 1;
    const bool sameJointed = m_jointed == m_wereJointed;
    return FrameSearch{m_placement, m_neighbours, last, {m_placement, m_jointed},
                       {bodies, m_placement, m_isLinked, rules.boundary}, sameJointed, {task}}.run(now);
}

bool ContactSearch::parallelSearch() const {
    return shouldRunParallel(m_neighbours.size(), kParallelPairs) ||
           shouldRunParallel(m_placement.proxies.size(), kParallelBodies);
}

} // namespace kp
