// b3DynamicTree_Rebuild и b3PartitionMid, Box3D be8c73189, MIT.

#include <dynamics/box_step/ShapeTree.h>

#include <algorithm>

namespace kp::boxstep {

ShapeTree::Leaf ShapeTree::leafOf(int index, const Node& node, bool still)
{
    return {index, {node.lower[0] + node.upper[0], node.lower[1] + node.upper[1], node.lower[2] + node.upper[2]}, still};
}

// Целая неподвижная ветвь становится одним листом построения. При большой высоте один раз раскрываем и такие ветви.
void ShapeTree::gather(int index, bool still, StepArray<Leaf>& leaves) const
{
    const Node& node = m_nodes[size_t(index)];
    if (node.leaf() || (!marked(index) && m_height <= kMaxDepth)) return leaves.push_back(leafOf(index, node, still));
    gather(node.child, still, leaves);
    gather(node.child + 1, still || (m_split && index == 0), leaves);
}

// Делит листья по середине самой длинной стороны рамки их центров, как b3PartitionMid; глубже 16 уровней — пополам по числу, чтобы дерево не
// вытянулось на скученных телах.
int ShapeTree::partitionMid(Leaf* leaves, int count, int depth)
{
    if (count <= 2 || depth >= 16) return count / 2;
    float low[3], high[3];
    for (int k = 0; k < 3; ++k) low[k] = high[k] = leaves[0].centre[k];
    for (int i = 1; i < count; ++i)
        for (int k = 0; k < 3; ++k) low[k] = std::min(low[k], leaves[i].centre[k]), high[k] = std::max(high[k], leaves[i].centre[k]);
    const float extent[3] = {high[0] - low[0], high[1] - low[1], high[2] - low[2]};
    const int axis = extent[0] >= extent[1] && extent[0] >= extent[2] ? 0 : extent[1] >= extent[2] ? 1 : 2;
    const float pivot = 0.5f * (low[axis] + high[axis]);
    const int left = int(std::partition(leaves, leaves + count, [&](const Leaf& leaf) { return leaf.centre[axis] < pivot; }) - leaves);
    return left > 0 && left < count ? left : count / 2;
}

void ShapeTree::copyBranch(int from, int to, int parent, int depth)
{
    Node node = m_nodes[size_t(from)];
    const int child = node.child;
    node.parent = parent;
    m_spareLeaves[size_t(to)] = m_leaves[size_t(from)];
    if (node.leaf()) {
        m_spareNodes[size_t(to)] = node;
        m_proxies[size_t(node.shape())].leaf = to, m_height = std::max(m_height, depth);
        return;
    }
    node.child = int(m_spareNodes.size()), m_spareNodes[size_t(to)] = node;
    m_spareNodes.resize(m_spareNodes.size() + 2), m_spareLeaves.resize(m_spareNodes.size());
    copyBranch(child, node.child, to, depth + 1);
    copyBranch(child + 1, node.child + 1, to, depth + 1);
}

void ShapeTree::build(Leaf* leaves, int count, int to, int parent, int depth, int split)
{
    if (count == 1) return copyBranch(leaves->node, to, parent, depth);
    if (!split) split = partitionMid(leaves, count, depth);
    const int left = int(m_spareNodes.size());
    m_spareNodes.resize(m_spareNodes.size() + 2), m_spareLeaves.resize(m_spareNodes.size());
    build(leaves, split, left, to, depth + 1);
    build(leaves + split, count - split, left + 1, to, depth + 1);
    Node& node = m_spareNodes[size_t(to)];
    node.enclose(m_spareNodes[size_t(left)], m_spareNodes[size_t(left) + 1]);
    node.parent = parent, node.child = left;
    m_spareLeaves[size_t(to)] = m_spareLeaves[size_t(left)] + m_spareLeaves[size_t(left) + 1];
}

// Ветви слева направо: целая ветвь не больше kRegionLeaves листьев идёт в нынешнюю область, пока та не полна, и открывает новую, если не
// помещается. Соседние ветви — соседние места. Телам без массы область не нужна: касание живёт в области подвижного.
void ShapeTree::nameRegions()
{
    int region = 0, filled = 0, rest = 0; // rest — листьев, которым область уже выбрана
    m_region.resize(m_proxies.size());
    StepArray<int> stack;
    if (!m_nodes.empty()) stack.push_back(m_split ? kMoving : 0);
    while (!stack.empty()) {
        const int index = stack.back(), leaves = m_leaves[size_t(index)];
        const Node& node = m_nodes[size_t(index)];
        stack.pop_back();
        if (!rest && leaves <= kRegionLeaves) {
            if (filled + leaves > kRegionLeaves) ++region, filled = 0;
            filled += leaves, rest = leaves;
        }
        if (node.leaf()) m_region[size_t(node.shape())] = region, --rest;
        else stack.push_back(node.child + 1), stack.push_back(node.child);
    }
    m_regions = size_t(region) + 1;
}

// Тела без массы — своей ветвью под корнем: рамка пола накрывает всю сцену, и с нею каждый её предок. Узлы этой ветви лежат первыми: пока
// она на месте, перестраиваются только узлы за нею.
void ShapeTree::buildTree(StepArray<Leaf>& leaves)
{
    m_height = 0, m_still = 0, m_shared = 0;
    m_spareNodes.clear(), m_spareLeaves.clear();
    if (!leaves.empty()) {
        m_spareNodes.reserve(2 * m_proxies.size() - 1), m_spareLeaves.reserve(2 * m_proxies.size() - 1);
        const int moving = int(std::partition(leaves.begin(), leaves.end(), [](const Leaf& leaf) { return !leaf.still; }) - leaves.begin());
        const int count = int(leaves.size());
        m_split = moving > 0 && moving < count;
        m_spareNodes.resize(m_split ? 3 : 1), m_spareLeaves.resize(m_spareNodes.size());
        if (m_split) {
            build(leaves.data() + moving, count - moving, kMoving + 1, 0, 1);
            m_still = int(m_spareNodes.size()), m_stillHeight = m_height;
            joinMoving(leaves.data(), moving);
        } else build(leaves.data(), count, 0, -1, 0);
    }
    finish(0);
}

void ShapeTree::joinMoving(Leaf* leaves, int count)
{
    build(leaves, count, kMoving, 0, 1);
    Node& root = m_spareNodes[0];
    root.enclose(m_spareNodes[kMoving], m_spareNodes[kMoving + 1]);
    root.parent = -1, root.child = kMoving;
    m_spareLeaves[0] = m_spareLeaves[kMoving] + m_spareLeaves[kMoving + 1];
}

// Новое дерево — на место прежнего; отметки узлов до same и так чисты, кроме корня и его детей.
void ShapeTree::finish(int same)
{
    m_nodes.swap(m_spareNodes), m_leaves.swap(m_spareLeaves);
    m_marks.resize(m_nodes.size());
    std::fill(m_marks.begin() + same, m_marks.end(), Mark{});
    for (int i = 0; i < std::min(same, kMoving + 2); ++i) m_marks[size_t(i)] = {};
    std::fill(m_moved.begin(), m_moved.end(), 0), std::fill(m_movedBody.begin(), m_movedBody.end(), 0);
    m_stale = false;
    nameRegions();
}

void ShapeTree::rebuild()
{
    if (!stale()) return;
    StepArray<Leaf> leaves;
    leaves.reserve(m_proxies.size());
    if (!m_split || marked(kMoving + 1) || m_height > kMaxDepth) {
        gather(0, false, leaves);
        return buildTree(leaves);
    }
    gather(kMoving, false, leaves);
    if (m_shared != m_still) { // запасное дерево получает ту же неподвижную ветвь один раз
        m_spareNodes.assign(m_nodes.begin(), m_nodes.begin() + m_still), m_spareLeaves.assign(m_leaves.begin(), m_leaves.begin() + m_still);
        m_spareNodes.reserve(2 * m_proxies.size() - 1), m_spareLeaves.reserve(2 * m_proxies.size() - 1);
        m_shared = m_still;
    }
    m_spareNodes.resize(size_t(m_still)), m_spareLeaves.resize(size_t(m_still));
    m_height = m_stillHeight;
    joinMoving(leaves.data(), int(leaves.size()));
    finish(m_still);
}

} // namespace kp::boxstep
