#include <collision/broadphase/DynamicTree.h>

namespace kp {

int DynamicTree::allocate(const Node& node) {
    if (m_free.empty()) {
        m_nodes.push_back(node);
        return int(m_nodes.size()) - 1;
    }
    const int index = m_free.back();
    m_free.pop_back();
    m_nodes[index] = node;
    return index;
}

void DynamicTree::release(int node) {
    m_nodes[node] = {{}, -1, -1, -1, -1, -1};
    m_free.push_back(node);
}

int DynamicTree::insert(const Bounds& bounds, int item) {
    const int leaf = allocate({bounds, -1, -1, -1, item, 0});
    if (m_root < 0) return m_root = leaf;
    // Сосед для нового листа. В узле два выбора: стать соседом самого узла — тогда появится новый
    // родитель с объединённым бруском — или спуститься в одного из потомков, и тогда все узлы на
    // пути вырастут. Берётся то, что прибавляет меньше площади.
    int sibling = m_root;
    while (!m_nodes[sibling].leaf()) {
        const Node& node = m_nodes[sibling];
        const Real combined = surfaceArea(enclosing(node.bounds, bounds));
        const Real growth = 2 * (combined - surfaceArea(node.bounds)); // на столько вырастет сам узел, если спуститься
        const auto descending = [&](int child) {
            const Node& c = m_nodes[child];
            const Real grown = surfaceArea(enclosing(c.bounds, bounds));
            return growth + (c.leaf() ? grown : grown - surfaceArea(c.bounds));
        };
        const Real left = descending(node.left);
        const Real right = descending(node.right);
        if (2 * combined < left && 2 * combined < right) break;
        sibling = left < right ? node.left : node.right;
    }

    const int grandparent = m_nodes[sibling].parent;
    const int parent = allocate(
        {enclosing(bounds, m_nodes[sibling].bounds), grandparent, sibling, leaf, -1, m_nodes[sibling].height + 1});
    m_nodes[sibling].parent = m_nodes[leaf].parent = parent;
    replaceChild(grandparent, sibling, parent);

    for (int node = parent; node >= 0; node = m_nodes[node].parent) {
        refit(node);
        node = balanced(node);
    }
    return leaf;
}

// Лист уходит вместе с родителем: место родителя занимает сосед листа, путь к корню выравнивается заново.
void DynamicTree::remove(int leaf) {
    const int parent = m_nodes[leaf].parent;
    release(leaf);
    if (parent < 0) return void(m_root = -1);
    const int sibling = m_nodes[parent].left == leaf ? m_nodes[parent].right : m_nodes[parent].left;
    const int grandparent = m_nodes[parent].parent;
    replaceChild(grandparent, parent, sibling);
    m_nodes[sibling].parent = grandparent;
    release(parent);
    for (int node = grandparent; node >= 0; node = m_nodes[node].parent) {
        refit(node);
        node = balanced(node);
    }
}

// Брусок и высота внутреннего узла — по его потомкам.
void DynamicTree::refit(int node) {
    Node& n = m_nodes[node];
    const Node& left = m_nodes[n.left];
    const Node& right = m_nodes[n.right];
    n.bounds = enclosing(left.bounds, right.bounds);
    n.height = 1 + (left.height > right.height ? left.height : right.height);
}

void DynamicTree::replaceChild(int parent, int from, int to) {
    if (parent < 0)
        m_root = to;
    else
        (m_nodes[parent].left == from ? m_nodes[parent].left : m_nodes[parent].right) = to;
}

// Если один потомок узла выше другого больше чем на единицу, высокий поднимается на место узла.
// Возвращает узел, который теперь стоит на этом месте.
int DynamicTree::balanced(int node) {
    const Node& n = m_nodes[node];
    const int tilt = m_nodes[n.right].height - m_nodes[n.left].height;
    if (tilt > 1) return raised(node, n.right, n.left);
    if (tilt < -1) return raised(node, n.left, n.right);
    return node;
}

// Поворот: tall, высокий потомок узла node, занимает его место. Узел становится потомком tall и
// вместо tall получает того из его потомков, что ниже; более высокий остаётся при tall.
int DynamicTree::raised(int node, int tall, int other) {
    const int first = m_nodes[tall].left;
    const int second = m_nodes[tall].right;
    const bool keepFirst = m_nodes[first].height > m_nodes[second].height;
    const int kept = keepFirst ? first : second;
    const int moved = keepFirst ? second : first;

    m_nodes[tall].parent = m_nodes[node].parent;
    replaceChild(m_nodes[node].parent, node, tall);
    m_nodes[tall].left = node;
    m_nodes[tall].right = kept;
    m_nodes[node].parent = tall;
    m_nodes[node].left = other;
    m_nodes[node].right = moved;
    m_nodes[moved].parent = node;
    refit(node);
    refit(tall);
    return tall;
}

} // namespace kp
