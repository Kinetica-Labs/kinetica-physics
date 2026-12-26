// Перестройка дерева рамок: b3DynamicTree_Rebuild и b3PartitionMid, Box3D be8c73189, MIT.
//
// Листья делятся сверху вниз пополам по середине самой длинной стороны рамки их центров. Поддерево, где
// ничего не сдвинулось, не разбирается: оно остаётся одним листом построения и переносится целиком.
//
// Тела без массы — своя ветвь под корнем: рамка пола накрывает всю сцену, и в общей ветви её получил бы каждый
// узел над полом. Пока в неподвижной ветви ничего не сдвинулось, перестраивается только ветвь тел с массой.

#include "ShapeTree.hpp"

#include <algorithm>

namespace kp {
namespace {

// Глубже этого уровня листья делятся пополам по числу, чтобы дерево не вытянулось на скученных телах.
constexpr int kMidpointDepth = 16;

// Ось самой длинной стороны; при равенстве — первая из x, y, z.
int longestAxis(const float (&extent)[3]) {
    if (extent[0] >= extent[1] && extent[0] >= extent[2]) return 0;
    if (extent[1] >= extent[2]) return 1;
    return 2;
}

} // namespace

// Одна перестройка: строит новое дерево в запасных массивах ShapeTree и меняет их с нынешними местами.
class ShapeTree::Rebuild {
    // Лист построения: узел нынешнего дерева, который не разбирается, — лист или нетронутое поддерево.
    struct Leaf {
        Leaf(int node, const Node& box, bool isStatic)
            : node(node),
              centre{box.lower[0] + box.upper[0], box.lower[1] + box.upper[1], box.lower[2] + box.upper[2]},
              isStatic(isStatic) {}

        int node;
        float centre[3]; // удвоенный центр рамки, м
        bool isStatic;   // часть тела без массы
    };

public:
    explicit Rebuild(ShapeTree& tree)
        : m_tree(tree), m_newNodes(tree.m_spareNodes), m_newLeafCounts(tree.m_spareLeafCounts) {}

    // Строит дерево над узлами-листьями, которые reset положил в m_nodes.
    void buildAll(const std::vector<Body>& parts) {
        StepArray<Leaf> leaves;
        leaves.reserve(parts.size());
        for (int i = 0; i < int(m_tree.m_nodes.size()); ++i) {
            const Node& node = m_tree.m_nodes[i];
            leaves.push_back(Leaf(i, node, parts[node.part()].hasInfiniteMass()));
        }
        buildFrom(leaves);
    }

    // Собирает дерево заново из того, что сдвинулось: целиком или одну ветвь тел с массой.
    void run() {
        StepArray<Leaf> leaves;
        leaves.reserve(m_tree.m_partBoxes.size());
        if (mustBuildAll()) {
            collectLeaves(kRoot, false, leaves);
            buildFrom(leaves);
            return;
        }

        collectLeaves(kDynamicBranch, false, leaves);
        copyStaticBranchOnce();
        // В строящемся дереве неподвижная ветвь остаётся на месте, ветвь тел с массой строится заново.
        const int staticEnd = m_tree.m_staticBranchEnd;
        m_newNodes.resize(staticEnd);
        m_newLeafCounts.resize(staticEnd);
        m_tree.m_height = m_tree.m_staticBranchHeight;
        buildBranch(leaves.data(), int(leaves.size()), kDynamicBranch, kRoot, 1);
        closeRoot();
        adoptNewTree(staticEnd);
    }

private:
    // Целиком дерево собирается, если у него одна ветвь, если в неподвижной ветви что-то сдвинулось или если
    // оно слишком высоко.
    bool mustBuildAll() const {
        return !m_tree.m_splitByMass || m_tree.isMarked(kStaticBranch) || m_tree.m_height > kMaxDepth;
    }

    // Листья построения под узлом index: поддерево без отметок остаётся одним листом. Слишком высокое дерево
    // разбирается до настоящих листьев и строится заново; m_height — высота нынешнего дерева. isStatic — узел
    // лежит в ветви тел без массы: это правый ребёнок корня.
    void collectLeaves(int index, bool isStatic, StepArray<Leaf>& leaves) const {
        const Node& node = m_tree.m_nodes[index];
        if (node.leaf() || (!m_tree.isMarked(index) && m_tree.m_height <= kMaxDepth)) {
            leaves.push_back(Leaf(index, node, isStatic));
            return;
        }
        collectLeaves(node.child, isStatic, leaves);
        collectLeaves(node.child + 1, isStatic || (m_tree.m_splitByMass && index == kRoot), leaves);
    }

    // Запасное дерево получает неподвижную ветвь нынешнего. Её узлы копируются один раз: после обмена
    // деревьев она лежит в обоих.
    void copyStaticBranchOnce() {
        const int staticEnd = m_tree.m_staticBranchEnd;
        if (m_tree.m_shared == staticEnd) return;

        m_newNodes.assign(m_tree.m_nodes.begin(), m_tree.m_nodes.begin() + staticEnd);
        m_newLeafCounts.assign(m_tree.m_leafCounts.begin(), m_tree.m_leafCounts.begin() + staticEnd);
        reserveWholeTree();
        m_tree.m_shared = staticEnd;
    }

    // Полное двоичное дерево над n листьями — 2n − 1 узлов.
    void reserveWholeTree() {
        m_newNodes.reserve(2 * m_tree.m_partBoxes.size() - 1);
        m_newLeafCounts.reserve(2 * m_tree.m_partBoxes.size() - 1);
    }

    // Строит дерево целиком. Тела без массы — своей ветвью под корнем, и её узлы лежат первыми.
    void buildFrom(StepArray<Leaf>& leaves) {
        m_tree.m_height = 0;
        m_tree.m_splitByMass = false;
        m_tree.m_staticBranchEnd = 0;
        m_tree.m_shared = 0;
        m_newNodes.clear();
        m_newLeafCounts.clear();
        if (!leaves.empty()) buildBranches(leaves);
        adoptNewTree(0);
    }

    // Две ветви под корнем, если есть листья и с массой, и без неё, иначе одна.
    void buildBranches(StepArray<Leaf>& leaves) {
        reserveWholeTree();
        const auto staticStart = std::partition(leaves.begin(), leaves.end(),
                                                [](const Leaf& leaf) { return !leaf.isStatic; });
        const int moving = int(staticStart - leaves.begin());
        const int count = int(leaves.size());
        m_tree.m_splitByMass = moving > 0 && moving < count;
        m_newNodes.resize(m_tree.m_splitByMass ? kTopNodes : 1);
        m_newLeafCounts.resize(m_newNodes.size());
        if (!m_tree.m_splitByMass) {
            buildBranch(leaves.data(), count, kRoot, -1, 0);
            return;
        }

        buildBranch(leaves.data() + moving, count - moving, kStaticBranch, kRoot, 1);
        m_tree.m_staticBranchEnd = int(m_newNodes.size());
        m_tree.m_staticBranchHeight = m_tree.m_height;
        buildBranch(leaves.data(), moving, kDynamicBranch, kRoot, 1);
        closeRoot();
    }

    // Место под двух детей подряд в строящемся дереве: номер левого.
    int addChildren() {
        const int left = int(m_newNodes.size());
        m_newNodes.resize(m_newNodes.size() + 2);
        m_newLeafCounts.resize(m_newNodes.size());
        return left;
    }

    // Строит в узле to ветвь над count листьями: делит их пополам и строит половины в двух новых узлах.
    void buildBranch(Leaf* leaves, int count, int to, int parent, int depth) {
        if (count == 1) {
            copyBranch(leaves->node, to, parent, depth);
            return;
        }

        const int split = partitionMid(leaves, count, depth);
        const int left = addChildren();
        buildBranch(leaves, split, left, to, depth + 1);
        buildBranch(leaves + split, count - split, left + 1, to, depth + 1);

        Node& node = m_newNodes[to];
        node.enclose(m_newNodes[left], m_newNodes[left + 1]);
        node.parent = parent;
        node.child = left;
        m_newLeafCounts[to] = m_newLeafCounts[left] + m_newLeafCounts[left + 1];
    }

    // Переносит поддерево from нынешнего дерева в узел to строящегося; частям записываются новые листья.
    void copyBranch(int from, int to, int parent, int depth) {
        Node node = m_tree.m_nodes[from];
        const int child = node.child;
        node.parent = parent;
        m_newLeafCounts[to] = m_tree.m_leafCounts[from];
        if (node.leaf()) {
            m_newNodes[to] = node;
            m_tree.m_partBoxes[node.part()].leaf = to;
            m_tree.m_height = std::max(m_tree.m_height, depth);
            return;
        }

        node.child = addChildren();
        m_newNodes[to] = node;
        copyBranch(child, node.child, to, depth + 1);
        copyBranch(child + 1, node.child + 1, to, depth + 1);
    }

    // Номер, с которого начинается правая половина листьев: они делятся по середине самой длинной стороны
    // рамки их центров, как в b3PartitionMid.
    static int partitionMid(Leaf* leaves, int count, int depth) {
        if (count <= 2 || depth >= kMidpointDepth) return count / 2;

        float low[3];
        float high[3];
        for (int k = 0; k < 3; ++k) low[k] = high[k] = leaves[0].centre[k];
        for (int i = 1; i < count; ++i)
            for (int k = 0; k < 3; ++k) {
                low[k] = std::min(low[k], leaves[i].centre[k]);
                high[k] = std::max(high[k], leaves[i].centre[k]);
            }

        const float extent[3] = {high[0] - low[0], high[1] - low[1], high[2] - low[2]};
        const int axis = longestAxis(extent);
        const float middle = 0.5f * (low[axis] + high[axis]);
        const auto isLeft = [&](const Leaf& leaf) { return leaf.centre[axis] < middle; };
        const int left = int(std::partition(leaves, leaves + count, isLeft) - leaves);
        return left > 0 && left < count ? left : count / 2; // все центры с одной стороны: делим по числу
    }

    // Корень охватывает обе ветви: тел с массой и без неё.
    void closeRoot() {
        Node& root = m_newNodes[kRoot];
        root.enclose(m_newNodes[kDynamicBranch], m_newNodes[kStaticBranch]);
        root.parent = -1;
        root.child = kDynamicBranch;
        m_newLeafCounts[kRoot] = m_newLeafCounts[kDynamicBranch] + m_newLeafCounts[kStaticBranch];
    }

    // Новое дерево становится нынешним. Первые cleanNodes узлов перенесены из прошлого дерева без отметок, кроме
    // трёх верхних: их отметил сдвинувшийся лист.
    void adoptNewTree(int cleanNodes) {
        m_tree.m_nodes.swap(m_newNodes);
        m_tree.m_leafCounts.swap(m_newLeafCounts);
        m_tree.m_marks.resize(m_tree.m_nodes.size());
        std::fill(m_tree.m_marks.begin() + cleanNodes, m_tree.m_marks.end(), Mark{});
        for (int i = 0; i < std::min(cleanNodes, kTopNodes); ++i) m_tree.m_marks[i] = {};
        std::fill(m_tree.m_moved.begin(), m_tree.m_moved.end(), 0);
        std::fill(m_tree.m_movedBody.begin(), m_tree.m_movedBody.end(), 0);
        m_tree.m_needsRebuild = false;
        assignRegions();
    }

    // Области идут по ветвям слева направо: целая ветвь не больше kRegionLeaves листьев попадает в нынешнюю
    // область, пока та не полна, и открывает новую, если не помещается. Так соседние ветви получают соседние
    // области. Телам без массы область не нужна: касание лежит в области подвижного тела.
    void assignRegions() {
        m_tree.m_region.resize(m_tree.m_partBoxes.size());
        int region = 0;
        int filled = 0;     // листьев в нынешней области
        int unassigned = 0; // листьев выбранной ветви, которым область ещё не записана
        StepArray<int> stack;
        if (!m_tree.m_nodes.empty()) stack.push_back(m_tree.m_splitByMass ? kDynamicBranch : kRoot);
        while (!stack.empty()) {
            const int index = stack.back();
            stack.pop_back();
            const int leavesUnder = m_tree.m_leafCounts[index];
            const Node& node = m_tree.m_nodes[index];
            if (unassigned == 0 && leavesUnder <= kRegionLeaves) {
                if (filled + leavesUnder > kRegionLeaves) {
                    ++region;
                    filled = 0;
                }
                filled += leavesUnder;
                unassigned = leavesUnder;
            }
            if (node.leaf()) {
                m_tree.m_region[node.part()] = region;
                --unassigned;
            } else {
                stack.push_back(node.child + 1);
                stack.push_back(node.child);
            }
        }
        m_tree.m_regions = size_t(region) + 1;
    }

    ShapeTree& m_tree;
    std::vector<Node>& m_newNodes; // строящееся дерево — запасные массивы m_tree
    std::vector<int>& m_newLeafCounts;
};

void ShapeTree::buildAll(const std::vector<Body>& parts) { Rebuild(*this).buildAll(parts); }

void ShapeTree::rebuild() {
    if (m_needsRebuild) Rebuild(*this).run();
}

} // namespace kp
