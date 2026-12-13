#include <collision/broadphase/DynamicTree.h>

namespace kp {

int DynamicTree::allocate(const Node& node) {
    if (m_free.empty()) return m_nodes.push_back(node), int(m_nodes.size()) - 1;
    const int index = m_free.back();
    m_free.pop_back();
    m_nodes[size_t(index)] = node;
    return index;
}

void DynamicTree::release(int node) { m_nodes[size_t(node)] = {{}, -1, -1, -1, -1, -1}, m_free.push_back(node); }

int DynamicTree::insert(const Bounds& bounds, int item) {
    const int leaf = allocate({bounds, -1, -1, -1, item, 0});
    if (m_root < 0) return m_root = leaf;
    // Сосед для нового листа. В узле два выбора: стать соседом самого узла — тогда появится новый
    // родитель с объединённым бруском — или спуститься в одного из потомков, и тогда все узлы на
    // пути вырастут. Берётся то, что прибавляет меньше площади.
    int sibling = m_root;
    while (!m_nodes[size_t(sibling)].leaf()) {
        const Node& node = m_nodes[size_t(sibling)];
        const Real combined = surfaceArea(enclosing(node.bounds, bounds));
        const Real growth = 2 * (combined - surfaceArea(node.bounds)); // на столько вырастет сам узел, если спуститься
        const auto descending = [&](int child) {
            const Node& c = m_nodes[size_t(child)];
            const Real grown = surfaceArea(enclosing(c.bounds, bounds));
            return growth + (c.leaf() ? grown : grown - surfaceArea(c.bounds));
        };
        const Real left = descending(node.left), right = descending(node.right);
        if (2 * combined < left && 2 * combined < right) break;
        sibling = left < right ? node.left : node.right;
    }

    const int grandparent = m_nodes[size_t(sibling)].parent;
    const int parent = allocate({enclosing(bounds, m_nodes[size_t(sibling)].bounds), grandparent, sibling, leaf, -1, m_nodes[size_t(sibling)].height + 1});
    m_nodes[size_t(sibling)].parent = m_nodes[size_t(leaf)].parent = parent;
    replaceChild(grandparent, sibling, parent);

    for (int node = parent; node >= 0; node = m_nodes[size_t(node)].parent) {
        refit(node);
        node = balanced(node);
    }
    return leaf;
}

// Лист уходит вместе с родителем: место родителя занимает сосед листа, путь к корню выравнивается заново.
void DynamicTree::remove(int leaf) {
    const int parent = m_nodes[size_t(leaf)].parent;
    release(leaf);
    if (parent < 0) return void(m_root = -1);
    const int sibling = m_nodes[size_t(parent)].left == leaf ? m_nodes[size_t(parent)].right : m_nodes[size_t(parent)].left;
    const int grandparent = m_nodes[size_t(parent)].parent;
    replaceChild(grandparent, parent, sibling);
    m_nodes[size_t(sibling)].parent = grandparent;
    release(parent);
    for (int node = grandparent; node >= 0; node = m_nodes[size_t(node)].parent) {
        refit(node);
        node = balanced(node);
    }
}

// Брусок и высота внутреннего узла — по его потомкам.
void DynamicTree::refit(int node) {
    Node& n = m_nodes[size_t(node)];
    const Node& left = m_nodes[size_t(n.left)];
    const Node& right = m_nodes[size_t(n.right)];
    n.bounds = enclosing(left.bounds, right.bounds);
    n.height = 1 + (left.height > right.height ? left.height : right.height);
}

void DynamicTree::replaceChild(int parent, int from, int to) {
    if (parent < 0) m_root = to;
    else (m_nodes[size_t(parent)].left == from ? m_nodes[size_t(parent)].left : m_nodes[size_t(parent)].right) = to;
}

// Если один потомок узла выше другого больше чем на единицу, высокий поднимается на место узла.
// Возвращает узел, который теперь стоит на этом месте.
int DynamicTree::balanced(int node) {
    const Node& n = m_nodes[size_t(node)];
    const int tilt = m_nodes[size_t(n.right)].height - m_nodes[size_t(n.left)].height;
    if (tilt > 1) return raised(node, n.right, n.left);
    if (tilt < -1) return raised(node, n.left, n.right);
    return node;
}

// Поворот: tall, высокий потомок узла node, занимает его место. Узел становится потомком tall и
// вместо tall получает того из его потомков, что ниже; более высокий остаётся при tall.
int DynamicTree::raised(int node, int tall, int other) {
    const int first = m_nodes[size_t(tall)].left, second = m_nodes[size_t(tall)].right;
    const bool keepFirst = m_nodes[size_t(first)].height > m_nodes[size_t(second)].height;
    const int kept = keepFirst ? first : second, moved = keepFirst ? second : first;

    m_nodes[size_t(tall)].parent = m_nodes[size_t(node)].parent;
    replaceChild(m_nodes[size_t(node)].parent, node, tall);
    m_nodes[size_t(tall)].left = node, m_nodes[size_t(tall)].right = kept;
    m_nodes[size_t(node)].parent = tall;
    m_nodes[size_t(node)].left = other, m_nodes[size_t(node)].right = moved;
    m_nodes[size_t(moved)].parent = node;
    refit(node);
    refit(tall);
    return tall;
}

} // namespace kp
