#pragma once
// Перестраиваемая часть дерева Box3D (MIT, THIRD_PARTY_NOTICES.md). Лист — выпуклая часть. До следующего поиска проверка пути читает прежние
// рамки.

#include <body/Body.h>
#include <collision/broadphase/Bounds.h>
#include <math/StepMemory.h>

#include <atomic>
#include <cstdint>
#ifdef __SSE2__
#include <emmintrin.h>
#endif
#include <utility>

namespace kp::boxstep {

constexpr Real kSpeculation = 0.02; // м
Bounds shapeBounds(const Body& proxy, Real padding);

class ShapeTree {
public:
    using Pair = std::pair<int, int>;
    // Часть сдвинулась; звать можно из разных потоков, каждую часть — один раз.
    void update(int shape, const Body& proxy);
    void reset(const std::vector<Body>& shapes, const std::vector<Pair>& owners);
    // Рамки ветвей — после сдвига листьев; false — все на месте. Дальше, до перестройки, дерево помнит, кто сдвинулся.
    bool refit();
    bool moved(int shape) const { return m_moved[size_t(shape)] != 0; }
    bool movedBody(int body) const { return m_movedBody[size_t(body)] != 0; } // хоть одна часть тела
    // Поиск пар, где сдвинулась хоть одна часть, порциями: пары внутри ветви a (b < 0) или между ветвями a и b, листьев в них — до leaves.
    struct Work { int a, b; };
    StepArray<Work> work(int leaves) const;
    void collide(Work work, StepArray<std::uint64_t>& found) const; // пара — меньшая часть в старших 32 битах, большая — в младших
    // Область части: соседние ветви дерева подряд, вместе не больше kRegionLeaves листьев. Меняется, когда дерево перестроено.
    int region(int shape) const { return m_region[size_t(shape)]; }
    size_t regions() const { return m_regions; }
    Bounds box(int shape) const; // раздутая рамка листа
    bool stale() const { return m_stale; }
    void rebuild();

    // Ветви, где есть лист тела, для которого верно wanted: query по ним прочие обходит стороной. Ветвь тел без массы — вся: у рельефа в ней
    // тысячи узлов, а нежеланных листьев — единицы.
    template<class Wanted> StepArray<unsigned char> branchesOf(const Wanted& wanted) const
    {
        StepArray<unsigned char> live(m_nodes.size(), 1);
        const auto look = [&](size_t i) {
            const Node& node = m_nodes[i];
            live[i] = node.leaf() ? wanted(m_owner[size_t(node.shape())]) : live[size_t(node.child)] | live[size_t(node.child) + 1];
        };
        for (size_t i = m_nodes.size(); i-- > size_t(m_still);) look(i); // родитель стоит раньше детей
        if (m_split) look(size_t(kMoving));
        return live;
    }
    template<class Visit> void query(const Bounds& bounds, const unsigned char* live, const Visit& visit) const
    {
        if (m_nodes.empty()) return;
        const Node probe(bounds, -1);
        int stack[2 * kMaxDepth + 2], count = 1;
        stack[0] = 0;
        while (count) {
            const int index = stack[--count];
            const Node& node = m_nodes[size_t(index)];
            if (!live[index] || !meet(node, probe)) continue;
            if (node.leaf()) visit(node.shape());
            else stack[count++] = node.child, stack[count++] = node.child + 1;
        }
    }

private:
    static constexpr int kMaxDepth = 48;
    static constexpr int kMoving = 1; // при двух ветвях под корнем: ветвь тел с массой, следом — без неё
    static constexpr int kRegionLeaves = 128; // меньше — больше граничных касаний и неполных пачек, больше — нечего делить между потоками

    // Рамка, округлённая до float наружу, и связи: половина строки кэша. Номер — в четвёртом числе каждой половины рамки.
    struct alignas(16) Node {
        float lower[3]{};
        int parent = -1;
        float upper[3]{};
        int child = 0; // левый из двух детей подряд, у листа — ~часть
        Node() = default;
        Node(const Bounds& box, int link);
        bool leaf() const { return child < 0; }
        int shape() const { return ~child; }
        void enclose(const Node& a, const Node& b);
    };
    static_assert(sizeof(float) != 4 || sizeof(Node) == 32);
    // Без ветвей: исход у соседних узлов не угадать.
    static bool meet(const Node& a, const Node& b)
    {
#ifdef __SSE2__
        const __m128 apart = _mm_or_ps(_mm_cmpgt_ps(_mm_load_ps(a.lower), _mm_load_ps(b.upper)), _mm_cmpgt_ps(_mm_load_ps(b.lower), _mm_load_ps(a.upper)));
        return (_mm_movemask_ps(apart) & 7) == 0; // четвёртые числа — номера
#else
        bool apart = false;
        for (int k = 0; k < 3; ++k) apart |= a.lower[k] > b.upper[k] || b.lower[k] > a.upper[k];
        return !apart;
#endif
    }
    struct Mark { // отметка узла: потоки встречаются на общих предках
        std::atomic<unsigned char> set{0};
        Mark() = default;
        Mark(const Mark& other) : set(other.set.load(std::memory_order_relaxed)) {}
        Mark& operator=(const Mark& other) { return set.store(other.set.load(std::memory_order_relaxed), std::memory_order_relaxed), *this; }
    };
    bool marked(int index) const { return m_marks[size_t(index)].set.load(std::memory_order_relaxed) != 0; }
    struct Proxy {
        Transform origin; // поза, от которой отмерен запас рамки
        Real margin = 0;  // м
        int leaf = -1;
    };
    struct Leaf {
        int node;
        float centre[3]; // удвоенный центр рамки, м
        bool still;      // части тел без массы
    };
    void mark(int index);
    void cross(int a, int b, StepArray<std::uint64_t>& found) const;
    void gather(int index, bool still, StepArray<Leaf>& leaves) const;
    static Leaf leafOf(int index, const Node& node, bool still);
    static int partitionMid(Leaf* leaves, int count, int depth);
    void copyBranch(int from, int to, int parent, int depth);
    void build(Leaf* leaves, int count, int to, int parent, int depth, int split = 0);
    void buildTree(StepArray<Leaf>& leaves);
    void joinMoving(Leaf* leaves, int count);
    void finish(int same);
    void nameRegions();

    std::vector<Node> m_nodes, m_spareNodes;
    std::vector<int> m_leaves, m_spareLeaves; // листьев в ветви узла
    std::vector<Mark> m_marks;                // по узлам: под ним есть сдвинутый лист
    // По частям:
    std::vector<Proxy> m_proxies;
    std::vector<int> m_owner, m_region;
    std::vector<unsigned char> m_moved;
    std::vector<unsigned char> m_movedBody; // по телам
    bool m_stale = false, m_split = false; // m_split — под корнем две ветви: тела с массой и без неё
    int m_height = 0, m_stillHeight = 0;
    int m_still = 0, m_shared = 0; // узлов до конца неподвижной ветви; из них уже лежит и в запасном дереве
    size_t m_regions = 0;
};

} // namespace kp::boxstep
