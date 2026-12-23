// Как b3UpdateBroadPhasePairs у Box3D: дерево ищет пары сдвинутых частей, список соседей обновляется слиянием по ключам.

#include "../threads/ColorPass.h"
#include <dynamics/box_step/Neighbours.h>

#include <algorithm>

namespace kp::boxstep {
namespace {

constexpr size_t kShelves = 64, kHauls = 48;

int firstOf(std::uint64_t pair) { return int(pair >> 32); }
int secondOf(std::uint64_t pair) { return int(std::uint32_t(pair)); }

} // namespace

// Находка одного задания: пары по полкам; полка k — pairs[end[k − 1], end[k]).
struct Neighbours::Haul {
    StepArray<std::uint64_t> pairs;
    StepArray<size_t> end;

    template<class ShelfOf> void sort(size_t shelves, const ShelfOf& shelfOf)
    {
        end.assign(shelves, 0);
        for (const std::uint64_t pair : pairs) ++end[shelfOf(pair)];
        for (size_t k = 1; k < shelves; ++k) end[k] += end[k - 1];
        StepArray<std::uint64_t> sorted(pairs.size());
        for (size_t i = pairs.size(); i-- > 0;) sorted[--end[shelfOf(pairs[i])]] = pairs[i];
        for (size_t k = 0; k + 1 < shelves; ++k) end[k] = end[k + 1];
        end.back() = pairs.size();
        pairs.swap(sorted);
    }
};

// По возрастанию ключей: подсчётом по первой части — у каждой единицы соседей, — затем внутри. У составных тел ключ — сначала оба тела, а
// части двух тел идут по своим номерам.
void Neighbours::sortShelf(StepArray<std::uint64_t>& found, int firstPart, int endPart, const Parts& parts)
{
    if (parts.compound) {
        const auto body = [&](int part) { return std::uint64_t(parts.owners[size_t(part)].first); };
        StepArray<std::pair<std::uint64_t, std::uint64_t>> keyed;
        keyed.reserve(found.size());
        for (const std::uint64_t pair : found) keyed.push_back({body(firstOf(pair)) << 32 | body(secondOf(pair)), pair});
        std::sort(keyed.begin(), keyed.end());
        for (size_t i = 0; i < found.size(); ++i) found[i] = keyed[i].second;
        return;
    }
    StepArray<size_t> begin(size_t(endPart - firstPart) + 1, 0);
    for (const std::uint64_t pair : found) ++begin[size_t(firstOf(pair) - firstPart)];
    size_t total = 0;
    for (size_t& place : begin) total += place, place = total;
    StepArray<std::uint64_t> sorted(found.size());
    for (const std::uint64_t pair : found) sorted[--begin[size_t(firstOf(pair) - firstPart)]] = pair;
    for (size_t k = 0; k + 1 < begin.size(); ++k)
        if (begin[k + 1] - begin[k] > 1) std::sort(sorted.begin() + std::ptrdiff_t(begin[k]), sorted.begin() + std::ptrdiff_t(begin[k + 1]));
    found.swap(sorted);
}

// Прежняя пара остаётся, если обе её части на местах; сдвинутая — если нашлась снова. Соседи двух тел лежат подряд, и у тел на местах они
// переходят разом: нового между ними не нашлось.
void Neighbours::merge(Shelf& shelf, const StepArray<std::uint64_t>& found, const ShapeTree& tree, const Parts& parts)
{
    const auto still = [&](const Pair& pair) { return !tree.movedBody(pair.key[0]) && !tree.movedBody(pair.key[1]); };
    if (found.empty() && std::all_of(shelf.pairs.begin(), shelf.pairs.end(), still)) return;
    const auto keyOf = [&](std::uint64_t pair) {
        const auto [i, p] = parts.owners[size_t(firstOf(pair))];
        const auto [j, q] = parts.owners[size_t(secondOf(pair))];
        return EntryKey{i, j, p, q};
    };
    std::vector<Pair>&pairs = shelf.pairs, &before = shelf.before;
    before.swap(pairs), pairs.clear(), pairs.reserve(before.size() + found.size());
    size_t next = 0;
    const auto insert = [&] { pairs.push_back({keyOf(found[next]), firstOf(found[next]), secondOf(found[next])}), ++next; };
    for (auto old = before.begin(); old != before.end();) {
        while (next < found.size() && earlierKey(keyOf(found[next]), old->key)) insert();
        if (still(*old)) {
            const auto end = std::find_if(old, before.end(), [&](const Pair& pair) { return pair.key[0] != old->key[0] || pair.key[1] != old->key[1]; });
            pairs.insert(pairs.end(), old, end), old = end;
            continue;
        }
        const bool again = next < found.size() && firstOf(found[next]) == old->partA && secondOf(found[next]) == old->partB;
        if (again || (!tree.moved(old->partA) && !tree.moved(old->partB))) pairs.push_back(*old), next += again;
        ++old;
    }
    while (next < found.size()) insert();
}

void Neighbours::update(ShapeTree& tree, const Parts& parts, SolverTask* task)
{
    if (!tree.refit()) return;
    const size_t bodies = parts.first.size() - 1;
    int shift = 0;
    while ((bodies - 1) >> shift >= kShelves) ++shift;
    m_shelves.resize(((bodies - 1) >> shift) + 1);
    const StepArray<ShapeTree::Work> works = tree.work(task ? 32 : int(parts.owners.size()));
    StepArray<Haul> hauls(std::min(works.size(), kHauls));
    const auto search = [&](size_t h) {
        for (size_t w = h * works.size() / hauls.size(); w < (h + 1) * works.size() / hauls.size(); ++w) tree.collide(works[w], hauls[h].pairs);
        hauls[h].sort(m_shelves.size(), [&](std::uint64_t pair) { return size_t(parts.owners[size_t(firstOf(pair))].first) >> shift; });
    };
    const auto place = [&](size_t k) {
        StepArray<std::uint64_t> found;
        for (const Haul& haul : hauls) found.insert(found.end(), haul.pairs.begin() + std::ptrdiff_t(k ? haul.end[k - 1] : 0), haul.pairs.begin() + std::ptrdiff_t(haul.end[k]));
        if (found.size() > 1) sortShelf(found, parts.first[k << shift], parts.first[std::min((k + 1) << shift, bodies)], parts);
        merge(m_shelves[k], found, tree, parts);
    };
    if (task) {
        const ColorPass round{task};
        round.jobs(FrameStage::pairs, hauls.size(), search), round.jobs(FrameStage::candidates, m_shelves.size(), place);
    } else {
        for (size_t h = 0; h < hauls.size(); ++h) search(h);
        for (size_t k = 0; k < m_shelves.size(); ++k) place(k);
    }
    m_count = 0;
    for (const Shelf& shelf : m_shelves) m_count += shelf.pairs.size();
}

StepArray<Neighbours::Range> Neighbours::ranges(size_t longest)
{
    StepArray<Range> all;
    for (Shelf& shelf : m_shelves)
        for (size_t begin = 0; begin < shelf.pairs.size(); begin += longest)
            all.push_back({shelf.pairs.data() + begin, shelf.pairs.data() + std::min(begin + longest, shelf.pairs.size())});
    return all;
}

} // namespace kp::boxstep
