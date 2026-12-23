#pragma once
// Соседи — пары частей разных тел, чьи бруски в дереве пересекаются, по возрастанию ключей. Живут между кадрами: заново ищутся только пары,
// где сдвинулась хоть одна часть. Полка — соседи нескольких тел подряд: полки раскладываются и сливаются врозь, а вместе идут по порядку.

#include <collision/EntrySearch.h>
#include <collision/narrowphase/BoxAxes.h>
#include <collision/narrowphase/GjkCore.h>
#include <dynamics/box_step/ShapeTree.h>

#include <limits>

namespace kp::boxstep {

class SolverTask;

class Neighbours {
public:
    struct Pair {
        EntryKey key;
        int partA, partB;
        BoxAxisCache axis{};    // ось разделения прошлого кадра, как b3SATCache
        SimplexCache simplex{}; // и симплекс GJK у круглых форм
        // Пара врозь, пока её сдвиг друг относительно друга от between и повороты не съели зазор: spare — он без запаса касания, м, вместе с
        // пройденным поворотами до замера (ShapePairSearch::distant).
        float between[3] = {};
        Real spare = -std::numeric_limits<Real>::infinity();
    };
    struct Range { // пары одного участка
        Pair *begin, *end;
        size_t size() const { return size_t(end - begin); }
    };
    struct Parts { // owners — тело и номер части в нём; first — первая часть каждого тела и конец
        const std::vector<std::pair<int, int>>& owners;
        const std::vector<int>& first;
        bool compound; // есть тела из нескольких частей
    };
    void clear() { m_shelves.clear(), m_count = 0; }
    void update(ShapeTree& tree, const Parts& parts, SolverTask* task);
    size_t size() const { return m_count; }
    StepArray<Range> ranges(size_t longest);

private:
    struct Shelf {
        std::vector<Pair> pairs, before; // before — место под прошлый кадр
    };
    struct Haul;
    static void sortShelf(StepArray<std::uint64_t>& found, int firstPart, int endPart, const Parts& parts);
    static void merge(Shelf& shelf, const StepArray<std::uint64_t>& found, const ShapeTree& tree, const Parts& parts);

    std::vector<Shelf> m_shelves;
    size_t m_count = 0;
};

} // namespace kp::boxstep
