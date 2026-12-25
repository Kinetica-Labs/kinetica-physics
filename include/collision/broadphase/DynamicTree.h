#pragma once
// Динамическое дерево ограничивающих брусков — для поиска тел, которые могут соприкоснуться.
//
// Лист дерева — брусок одного тела; внутренний узел — брусок, охватывающий двух потомков. Запрос
// «что пересекается с этим бруском» спускается только в те узлы, с которыми брусок пересёкся,
// поэтому вместо всех тел просматривает порядка log n.
//
// Новый лист вставляется туда, где суммарная площадь поверхности узлов вырастет меньше всего:
// площадь бруска пропорциональна вероятности, что случайный запрос в него попадёт, и дерево с
// меньшей суммой площадей в среднем отвечает быстрее. После вставки путь к корню выравнивается
// поворотами, как в АВЛ-дереве: высоты потомков любого узла различаются не больше чем на единицу,
// поэтому высота дерева не превышает примерно 1,44 log₂ n. Лист можно вынуть (remove): его место у родителя
// занимает сосед, путь к корню выравнивается так же; освобождённые узлы идут под следующие вставки.
// Catto, «Dynamic Bounding Volume Hierarchies», Game Developers Conference, 2019.

#include <collision/broadphase/Bounds.h>

#include <vector>

namespace kp {

class DynamicTree {
public:
    struct Node {
        Bounds bounds;
        int parent = -1, left = -1, right = -1;
        int item = -1;  // у листа — номер того, что в нём лежит
        int height = 0; // у листа ноль
        bool leaf() const { return left < 0; }
    };

    // Место под items листьев сразу: дерево из n листьев — это 2n − 1 узел.
    void reserve(int items) { m_nodes.reserve(size_t(2 * items)); }
    // Возвращает номер листа — по нему лист вынимается.
    int insert(const Bounds& bounds, int item);
    void remove(int leaf);

    // Вызывает visit(item) для каждого листа, брусок которого пересекается с bounds.
    template<class Visit> void query(const Bounds& bounds, Visit&& visit) const {
        if (m_root < 0) return;
        int stack[kMaxHeight + 1], size = 0; // обход в глубину держит в стеке не больше высоты дерева плюс один узел
        stack[size++] = m_root;
        while (size > 0) {
            const Node& node = m_nodes[stack[--size]];
            if (!overlapping(node.bounds, bounds)) continue;
            if (node.leaf())
                visit(node.item);
            else {
                stack[size++] = node.left;
                stack[size++] = node.right;
            }
        }
    }

    // У пары листьев один ближайший общий предок. Его дети содержат по одному листу этой пары.
    template<class Visit> void queryPairs(Visit&& visit) const {
        for (const Node& node : m_nodes)
            if (!node.leaf()) crossPairs(node.left, node.right, visit);
    }

    int height() const { return m_root < 0 ? 0 : m_nodes[m_root].height; }
    int root() const { return m_root; }
    // Все узлы, и освобождённые: у тех высота −1, и они выглядят как лист без бруска.
    const std::vector<Node>& nodes() const { return m_nodes; }

private:
    template<class Visit> void crossPairs(int first, int second, Visit& visit) const {
        const Node& a = m_nodes[first];
        const Node& b = m_nodes[second];
        if (!overlapping(a.bounds, b.bounds)) return;
        if (a.leaf() && b.leaf()) {
            visit(a.item, b.item);
        } else if (a.height >= b.height) {
            crossPairs(a.left, second, visit);
            crossPairs(a.right, second, visit);
        } else {
            crossPairs(first, b.left, visit);
            crossPairs(first, b.right, visit);
        }
    }

    static constexpr int kMaxHeight = 96; // с запасом: выровненному дереву из 2³² листьев хватает 47

    int allocate(const Node& node);
    void release(int node);
    void refit(int node);
    int balanced(int node);
    int raised(int node, int tall, int other);
    void replaceChild(int parent, int from, int to);

    std::vector<Node> m_nodes;
    std::vector<int> m_free; // освобождённые узлы
    int m_root = -1;
};

} // namespace kp
