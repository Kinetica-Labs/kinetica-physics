#pragma once
// В движке два дерева: broadphase/DynamicTree — у точного шага, ShapeTree — у основного.
//
// Лист ShapeTree — выпуклая часть тела. Рамка листа раздута на запас (margin): пока часть не ушла от позы
// замера дальше запаса, рамка не меняется. Ушедшую часть update отмечает вместе с путём от неё к корню; refit
// подтягивает рамки отмеченных ветвей, MovedParts ищет пары рамок с отмеченной частью, а rebuild собирает
// дерево заново, чтобы оно не вытягивалось.
//
// Приёмы — b3DynamicTree у Box3D (be8c73189, MIT, THIRD_PARTY_NOTICES.md).

#include <body/Body.h>
#include <collision/broadphase/Bounds.h>
#include <collision/narrowphase/ContactMargin.h>
#include <math/StepMemory.h>

#include <atomic>
#include <cstdint>
#ifdef __SSE2__
#include <emmintrin.h>
#endif
#include <utility>

namespace kp {

// Рамка части по осям мира, раздутая на padding, м. partBody — часть, взятая как тело: position — начало осей
// её формы.
Bounds shapeBounds(const Body& partBody, Real padding);

class ShapeTree {
public:
    using PartOwner = std::pair<int, int>; // тело и номер части в нём

    // Строит дерево заново; owners[i] — тело и номер части i. Первый поиск пар увидит все пары.
    void reset(const std::vector<Body>& parts, const std::vector<PartOwner>& owners);
    // Рамка части измеряется заново, если часть ушла от позы прошлого замера дальше запаса или быстра. growth —
    // на сколько её путь за кадр раздувает рамку с каждой стороны по каждой оси, м; у медленной части ноль, и
    // рамка прежняя до бита. Рамка быстрой части меряется каждый кадр, пока часть быстра, и ещё раз после. Пара,
    // где быстры обе части, становится соседями до встречи; быстрая с медленной — как прежде, по рамке без
    // пути: её путь проверяет ContactSearch::sweepFraction. Путь от листа к корню отмечается. Звать можно из
    // разных потоков, каждую часть — один раз.
    void update(int part, const Body& partBody, Vector3 growth);
    // Подтягивает рамки ветвей к сдвинутым листьям; false — сдвинутых нет.
    // До перестройки дерево помнит, кто сдвинулся (MovedParts).
    bool refit();
    Bounds bounds(int part) const; // раздутая рамка листа

    // Части, сдвинувшиеся после прошлой перестройки, и пары рамок, где есть хоть одна из них.
    // Звать после refit.
    class MovedParts {
    public:
        // Участок поиска: пары внутри ветви first (second < 0) или между ветвями first и second.
        struct Chunk {
            int first, second;
        };
        explicit MovedParts(const ShapeTree& tree) : m_tree(tree) {}

        bool includes(int part) const { return m_tree.m_moved[part] != 0; }
        bool includesBody(int body) const { return m_tree.m_movedBody[body] != 0; } // хоть одна часть тела
        // Делит поиск на участки не больше maxLeaves листьев, чтобы раздать их потокам.
        StepArray<Chunk> split(int maxLeaves) const;
        // Находит пары частей разных тел в участке, по одному разу. Пара — в одном числе: меньший номер части
        // в старших 32 битах, больший в младших.
        void findPairs(Chunk chunk, StepArray<std::uint64_t>& found) const;

    private:
        void findCrossPairs(int first, int second, StepArray<std::uint64_t>& found) const;

        const ShapeTree& m_tree;
    };

    // Область части: соседние ветви дерева подряд, вместе не больше kRegionLeaves листьев. Перестройка
    // меняет области.
    int region(int part) const { return m_region[part]; }
    size_t regions() const { return m_regions; }

    bool needsRebuild() const { return m_needsRebuild; }
    void rebuild();

    // Отмечает ветви, где есть лист тела, для которого верно wanted: query обходит остальные стороной. Ветвь
    // тел без массы отмечена вся: у рельефа в ней тысячи узлов, и считать их дороже, чем обойти несколько
    // лишних листьев.
    template<class Wanted> StepArray<unsigned char> branchesOf(const Wanted& wanted) const {
        StepArray<unsigned char> isLive(m_nodes.size(), 1);
        const auto markNode = [&](size_t i) {
            const Node& node = m_nodes[i];
            isLive[i] = node.leaf() ? wanted(m_owner[node.part()]) : isLive[node.child] | isLive[node.child + 1];
        };
        // Дети стоят позже родителя, поэтому с конца дети отмечаются раньше него.
        for (size_t i = m_nodes.size(); i-- > size_t(m_staticBranchEnd);) markNode(i);
        if (m_splitByMass) markNode(kDynamicBranch);
        return isLive;
    }
    // Зовёт visit(часть) для каждого листа, чья рамка пересекает bounds, среди ветвей с isLive[узел] != 0.
    template<class Visit> void query(const Bounds& bounds, const unsigned char* isLive, const Visit& visit) const {
        if (m_nodes.empty()) return;

        const Node probe(bounds, -1);
        int stack[2 * kMaxDepth + 2];
        int count = 1;
        stack[0] = kRoot;
        while (count) {
            const int index = stack[--count];
            const Node& node = m_nodes[index];
            if (!isLive[index] || !overlaps(node, probe)) continue;
            if (node.leaf()) {
                visit(node.part());
                continue;
            }
            stack[count++] = node.child;
            stack[count++] = node.child + 1;
        }
    }

private:
    class Rebuild; // собирает дерево заново: ShapeTreeRebuild.cpp

    // Если есть тела и с массой, и без неё, под корнем две ветви: тел с массой (узел 1) и без неё (узел 2).
    // Узлы неподвижной ветви лежат сразу за тремя верхними, подвижной — за неподвижной: пока в неподвижной
    // ничего не сдвинулось, перестраиваются только последние.
    static constexpr int kRoot = 0;
    static constexpr int kDynamicBranch = 1;
    static constexpr int kStaticBranch = 2;
    static constexpr int kTopNodes = 3;
    // Дерево выше этого (в уровнях) собирается заново целиком; стек обхода вмещает 2 · kMaxDepth + 2 узлов.
    static constexpr int kMaxDepth = 48;
    // Меньше листьев — больше касаний между областями и неполных пачек; больше — нечего делить потокам.
    static constexpr int kRegionLeaves = 128;

    // Узел: рамка, округлённая наружу до float, и связи. Это половина строки кэша; номера родителя и детей
    // лежат в четвёртых числах половин рамки, чтобы overlaps брал каждую половину одной загрузкой SSE.
    struct alignas(16) Node {
        float lower[3]{};
        int parent = -1;
        float upper[3]{};
        int child = 0; // левый из двух детей подряд; у листа — ~номер части
        Node() = default;
        Node(const Bounds& box, int child);
        bool leaf() const { return child < 0; }
        int part() const { return ~child; }
        void enclose(const Node& first, const Node& second);
    };
    static_assert(sizeof(float) != 4 || sizeof(Node) == 32);

    // Рамки пересекаются или касаются. Написано без ветвлений: исход у соседних узлов угадать нельзя.
    static bool overlaps(const Node& first, const Node& second) {
#ifdef __SSE2__
        const __m128 apart = _mm_or_ps(_mm_cmpgt_ps(_mm_load_ps(first.lower), _mm_load_ps(second.upper)),
                                       _mm_cmpgt_ps(_mm_load_ps(second.lower), _mm_load_ps(first.upper)));
        return (_mm_movemask_ps(apart) & 7) == 0; // четвёртые числа — номера узлов, их маска отбрасывает
#else
        bool apart = false;
        for (int k = 0; k < 3; ++k) apart |= first.lower[k] > second.upper[k] || second.lower[k] > first.upper[k];
        return !apart;
#endif
    }

    // Отметка узла: под ним есть сдвинутый лист. Потоки отмечают пути от разных листьев и встречаются на
    // общих предках, поэтому отметка атомарна; копируется как число, чтобы вектор отметок мог менять размер.
    struct Mark {
        std::atomic<unsigned char> flag{0};
        Mark() = default;
        Mark(const Mark& other) : flag(other.flag.load(std::memory_order_relaxed)) {}
        Mark& operator=(const Mark& other) {
            flag.store(other.flag.load(std::memory_order_relaxed), std::memory_order_relaxed);
            return *this;
        }
    };
    bool isMarked(int node) const { return m_marks[node].flag.load(std::memory_order_relaxed) != 0; }

    // Запись части: поза, от которой отмерен запас рамки, сам запас и лист в дереве.
    struct PartBox {
        Transform builtPose;
        Real margin = 0;     // м
        int leaf = -1;       // номер узла; −1 — у части нет формы
        bool isFast = false; // рамка раздута на путь за кадр
        Vector3 growth;      // м: на сколько путь раздул рамку с каждой стороны по каждой оси
    };

    bool canMeet(int firstPart, int secondPart) const;
    void markPath(int leaf);
    void buildAll(const std::vector<Body>& parts);

    std::vector<Node> m_nodes;
    std::vector<int> m_leafCounts; // листьев под узлом
    std::vector<Mark> m_marks;     // по узлам
    // По частям:
    std::vector<PartBox> m_partBoxes;
    std::vector<int> m_owner; // тело части
    std::vector<int> m_region;
    std::vector<unsigned char> m_moved; // часть сдвинулась после прошлой перестройки
    // По телам:
    std::vector<unsigned char> m_movedBody; // сдвинулась хоть одна часть

    bool m_needsRebuild = false;
    bool m_splitByMass = false; // под корнем две ветви: тела с массой и без неё
    int m_staticBranchEnd = 0;  // узлы неподвижной ветви кончаются здесь
    size_t m_regions = 0;

    // Для перестройки: запасное дерево, где строится следующее, и высота нынешнего.
    std::vector<Node> m_spareNodes;
    std::vector<int> m_spareLeafCounts;
    int m_height = 0;             // глубина самого глубокого листа
    int m_staticBranchHeight = 0; // то же у неподвижной ветви
    int m_shared = 0;             // сколько узлов неподвижной ветви уже лежит и в запасном дереве
};

} // namespace kp
