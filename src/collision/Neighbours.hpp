#pragma once
// Соседи — пары частей разных тел, чьи рамки в дереве (ShapeTree) пересекаются, по возрастанию ключей. Список
// живёт между кадрами: заново ищутся только пары, где сдвинулась хоть одна часть, и вливаются в прежний
// список слиянием по ключам. Пары лежат в корзинах: в корзине — соседи нескольких тел подряд. Каждая корзина
// раскладывается и вливается отдельно, а вместе корзины идут по возрастанию ключей.

#include "EntrySearch.hpp"
#include "ShapeTree.hpp"
#include "collision/narrowphase/WideHullAxes.hpp"
#include "collision/narrowphase/Gjk.hpp"

#include <limits>

namespace kp {

class FrameScheduler;

class Neighbours {
public:
    struct Pair {
        EntryKey key; // оба тела и номера частей в них; по ключу пары и упорядочены
        int partA, partB;
        SeparatingAxisCache axisCache{}; // ось разделения прошлого кадра, как b3SATCache
        SimplexCache simplexCache{};     // и симплекс GJK у круглых форм
        // Пара прошлый раз была врозь. between — вектор между центрами рамок частей в тот миг, slack — на сколько
        // зазор тогда превышал досягаемость касания, м, плюс путь поворотов обеих частей до того мига. Пока сдвиг
        // центров от between, ход за кадр и повороты не съели slack, касания нет (PairCulling::meetingIndices).
        float between[3] = {};
        Real slack = -std::numeric_limits<Real>::infinity();
    };
    struct Range { // подряд идущие пары одной корзины: их проверяет один поток
        Pair *begin, *end;
        size_t size() const { return size_t(end - begin); }
    };
    struct Parts {
        const std::vector<std::pair<int, int>>& owners; // по частям: тело и номер части в нём
        const std::vector<int>& firstPartOfBody;        // первая часть каждого тела и, в конце, число частей
        bool compound;                                  // есть тела из нескольких частей
    };

    // Забывает всех соседей: части стали другими.
    void clear() {
        m_buckets.clear();
        m_count = 0;
    }
    // Подтягивает дерево и вливает в список пары сдвинувшихся частей. С планировщиком кадра поиск идёт
    // потоками.
    void update(ShapeTree& tree, const Parts& parts, FrameScheduler* task);
    size_t size() const { return m_count; }
    // Весь список кусками не длиннее longest пар, каждый — внутри одной корзины.
    StepArray<Range> ranges(size_t longest);

private:
    struct Bucket {
        std::vector<Pair> pairs;
        std::vector<Pair> previous; // место под пары прошлого кадра при слиянии
    };
    struct Findings;
    static void sortBucket(StepArray<std::uint64_t>& found, int firstPart, int endPart, const Parts& parts);
    static void merge(Bucket& bucket, const StepArray<std::uint64_t>& found, const ShapeTree::MovedParts& moved,
                      const Parts& parts);

    std::vector<Bucket> m_buckets;
    size_t m_count = 0;
};

} // namespace kp
