// Рамки частей в дереве и поиск пар среди сдвинувшихся. Рамка части меряется заново, когда часть ушла от позы
// замера дальше запаса; путь от листа к корню отмечается, и подтягиваются и обходятся лишь отмеченные ветви.
//
// Box3D be8c73189, dynamic_tree.c и broad_phase.c, MIT.

#include "ShapeTree.hpp"
#include "collision/ContactPair.hpp"
#include "collision/ReachBounds.hpp"
#include "collision/shapes/ConvexHull.hpp"

#include <algorithm>

namespace kp {
namespace {

// Досягаемость: на таком зазоре между поверхностями у частей уже ищется касание.
constexpr Real kReach = kSpeculativeDistance + kContactDistance;
constexpr Real kMarginShare = Real(0.125); // доля радиуса подвижной части
constexpr Real kMaxMargin = Real(0.05);    // м
// Сдвиг границы наружу, доля её величины: около шага последнего разряда float, и рамка во float заведомо не
// уже рамки в Real.
constexpr float kOutwardShare = 1.2e-7f;

// Запас рамки сверх досягаемости, м (b3ComputeShapeMargin и b3UpdateShapeAABBs, shape.c): у подвижной части —
// kMarginShare радиуса, но не больше kMaxMargin, у неподвижной — зазор упреждения.
Real marginOf(const Body& partBody) {
    return partBody.hasInfiniteMass() ? kSpeculativeDistance : std::min(kMaxMargin, kMarginShare * partBody.boundingRadius());
}

// Рамка держит часть, пока её точки не ушли от позы замера дальше запаса. Уход самой далёкой точки — сдвиг
// части плюс хорда её поворота: 2 sin(θ/2) · radius.
bool exceedsMargin(const Transform& pose, const Transform& builtPose, Real radius, Real margin) {
    const Real shift = (pose.position - builtPose.position).length();
    const Real turn = rotationChord(pose.orientation, builtPose.orientation) * radius;
    return shift + turn > margin;
}

// Граница рамки во float, округлённая наружу: direction — куда, −1 вниз или 1 вверх.
float outward(Real value, float direction) {
    const float rounded = float(value);
    const float magnitude = rounded < 0 ? -rounded : rounded;
    return rounded + direction * magnitude * kOutwardShare;
}

} // namespace

// Рамка части по осям мира, как reachBoundsOf. У многогранника шесть направлений считаются за один обход вершин,
// а не шестью вызовами hullSupport, и числа те же: проекция на ось −l равна −(v·l) точно, а у вершин с равной
// проекцией и значение одно. axes[k] — ось мира k в осях части.
Bounds shapeBounds(const Body& partBody, Real padding) {
    const ConvexHull* hull = partBody.shape->hull();
    if (!hull) {
        const auto support = [&](Vector3 local) { return partBody.shape->support(local); };
        // Часть не движется: скорость, тяжесть и время равны нулю, а зазор — padding.
        return reachBoundsOf(partBody.position, partBody.orientation, partBody.shape->radius, support, 0, {}, 0,
                             padding, 0);
    }

    const Quaternion& q = partBody.orientation;
    const Vector3 axes[3] = {q.rotateInverse({1, 0, 0}), q.rotateInverse({0, 1, 0}), q.rotateInverse({0, 0, 1})};
    const std::vector<Vector3>& vertices = hull->vertices();
    Real high[3];
    Real low[3];
    for (int k = 0; k < 3; ++k) high[k] = low[k] = vertices[0].dot(axes[k]);
    for (size_t i = 1; i < vertices.size(); ++i)
        for (int k = 0; k < 3; ++k) {
            const Real projection = vertices[i].dot(axes[k]);
            high[k] = projection > high[k] ? projection : high[k];
            low[k] = projection < low[k] ? projection : low[k];
        }

    const Real grow = hull->radius + padding;
    return {partBody.position + Vector3{low[0] - grow, low[1] - grow, low[2] - grow},
            partBody.position + Vector3{high[0] + grow, high[1] + grow, high[2] + grow}};
}

ShapeTree::Node::Node(const Bounds& box, int child)
    : lower{outward(box.lower.x, -1), outward(box.lower.y, -1), outward(box.lower.z, -1)},
      upper{outward(box.upper.x, 1), outward(box.upper.y, 1), outward(box.upper.z, 1)},
      child(child) {}

void ShapeTree::Node::enclose(const Node& first, const Node& second) {
    for (int k = 0; k < 3; ++k) {
        lower[k] = first.lower[k] < second.lower[k] ? first.lower[k] : second.lower[k];
        upper[k] = first.upper[k] > second.upper[k] ? first.upper[k] : second.upper[k];
    }
}

void ShapeTree::reset(const std::vector<Body>& parts, const std::vector<PartOwner>& owners) {
    m_nodes.clear();
    m_leafCounts.clear();
    m_partBoxes.assign(parts.size(), {});
    m_owner.resize(parts.size());
    m_moved.assign(parts.size(), 0);
    m_movedBody.assign(owners.empty() ? 0 : size_t(owners.back().first) + 1, 0);

    // Узел-лист на каждую часть с формой; дерево над ними строит buildAll.
    for (size_t i = 0; i < parts.size(); ++i) {
        const Body& partBody = parts[i];
        m_owner[i] = owners[i].first;
        if (!partBody.shape) continue;

        PartBox& box = m_partBoxes[i];
        box.builtPose = {partBody.position, partBody.orientation};
        box.margin = marginOf(partBody);
        m_nodes.emplace_back(shapeBounds(partBody, kReach + box.margin), ~int(i));
        m_leafCounts.push_back(1);
    }
    buildAll(parts);

    // Первый поиск — по всем парам.
    for (Mark& mark : m_marks) mark.flag.store(1, std::memory_order_relaxed);
    std::fill(m_moved.begin(), m_moved.end(), 1);
    std::fill(m_movedBody.begin(), m_movedBody.end(), 1);
}

void ShapeTree::update(int part, const Body& partBody, Vector3 growth) {
    PartBox& box = m_partBoxes[part];
    if (box.leaf < 0 || !partBody.shape) return;

    const Transform pose{partBody.position, partBody.orientation};
    const bool isFast = growth.x > 0 || growth.y > 0 || growth.z > 0;
    if (!isFast && !box.isFast && !exceedsMargin(pose, box.builtPose, partBody.boundingRadius(), box.margin)) return;

    box.builtPose = pose;
    box.margin = marginOf(partBody);
    box.isFast = isFast;
    box.growth = growth;
    Bounds bounds = shapeBounds(partBody, kReach + box.margin);
    if (isFast) bounds = {bounds.lower - growth, bounds.upper + growth};
    Node& leaf = m_nodes[box.leaf];
    const int parent = leaf.parent;
    leaf = Node(bounds, ~part);
    leaf.parent = parent;
    m_moved[part] = 1;
    m_movedBody[m_owner[part]] = 1;
    markPath(box.leaf);
}

// Отмечает лист и его предков до первого уже отмеченного: выше предки отмечены тем, кто отметил его
// (b3DynamicTree_MarkProxyMoved).
void ShapeTree::markPath(int leaf) {
    for (int index = leaf; index >= 0 && !isMarked(index); index = m_nodes[index].parent)
        m_marks[index].flag.store(1, std::memory_order_relaxed);
}

bool ShapeTree::refit() {
    if (m_nodes.size() < 2 || !isMarked(kRoot)) return false;

    // Родитель стоит раньше детей, поэтому с конца дети подтягиваются раньше родителя.
    const auto refitRange = [&](int begin, int end) {
        for (int i = end; i-- > begin;)
            if (Node& node = m_nodes[i]; !node.leaf() && isMarked(i))
                node.enclose(m_nodes[node.child], m_nodes[node.child + 1]);
    };
    refitRange(m_staticBranchEnd, int(m_nodes.size()));
    if (m_splitByMass) {
        // Неподвижная ветвь подтягивается, только если в ней что-то отмечено; три верхних узла — всегда.
        if (isMarked(kStaticBranch)) refitRange(kTopNodes, m_staticBranchEnd);
        refitRange(kRoot, kTopNodes);
    }
    m_needsRebuild = true;
    return true;
}

Bounds ShapeTree::bounds(int part) const {
    const Node& node = m_nodes[m_partBoxes[part].leaf];
    return {{node.lower[0], node.lower[1], node.lower[2]}, {node.upper[0], node.upper[1], node.upper[2]}};
}

// Рамки листьев уже пересекаются. Если быстра только одна часть, пара встречается по рамке этой части без
// пути: быстрое тело против медленного ведёт проверка пути (ContactSearch::sweepFraction), а площадка издали
// дала бы удар в воздухе.
bool ShapeTree::canMeet(int firstPart, int secondPart) const {
    const PartBox& first = m_partBoxes[firstPart];
    const PartBox& second = m_partBoxes[secondPart];
    if (first.isFast == second.isFast) return true;

    const PartBox& fast = first.isFast ? first : second;
    const Node& fastNode = m_nodes[fast.leaf];
    const Node& slowNode = m_nodes[(first.isFast ? second : first).leaf];
    const float growth[3] = {float(fast.growth.x), float(fast.growth.y), float(fast.growth.z)};
    for (int k = 0; k < 3; ++k)
        if (fastNode.lower[k] + growth[k] > slowNode.upper[k] || slowNode.lower[k] > fastNode.upper[k] - growth[k])
            return false;
    return true;
}

StepArray<ShapeTree::MovedParts::Chunk> ShapeTree::MovedParts::split(int maxLeaves) const {
    StepArray<Chunk> chunks;
    StepArray<Chunk> pending;
    pending.push_back({kRoot, -1});
    while (!pending.empty()) {
        const auto [first, second] = pending.back();
        pending.pop_back();
        const Node& firstNode = m_tree.m_nodes[first];
        const int firstLeaves = m_tree.m_leafCounts[first];

        // Пары внутри одной ветви: целиком, если ветвь мала, иначе — по половинам и между ними.
        if (second < 0) {
            if (!m_tree.isMarked(first) || firstNode.leaf()) continue;
            if (firstLeaves <= maxLeaves) {
                chunks.push_back({first, second});
                continue;
            }
            pending.push_back({firstNode.child, firstNode.child + 1});
            pending.push_back({firstNode.child + 1, -1});
            pending.push_back({firstNode.child, -1});
            continue;
        }

        // Пары между двумя ветвями: целиком, если вместе они малы, иначе раскрывается та, где листьев больше.
        const Node& secondNode = m_tree.m_nodes[second];
        const int secondLeaves = m_tree.m_leafCounts[second];
        if ((!m_tree.isMarked(first) && !m_tree.isMarked(second)) || !overlaps(firstNode, secondNode)) continue;
        if (firstLeaves + secondLeaves <= maxLeaves) {
            chunks.push_back({first, second});
        } else if (firstLeaves >= secondLeaves) {
            pending.push_back({firstNode.child + 1, second});
            pending.push_back({firstNode.child, second});
        } else {
            pending.push_back({first, secondNode.child + 1});
            pending.push_back({first, secondNode.child});
        }
    }
    return chunks;
}

void ShapeTree::MovedParts::findPairs(Chunk chunk, StepArray<std::uint64_t>& found) const {
    if (chunk.second >= 0) {
        findCrossPairs(chunk.first, chunk.second, found);
        return;
    }

    const Node& node = m_tree.m_nodes[chunk.first];
    if (node.leaf() || !m_tree.isMarked(chunk.first)) return;
    findPairs({node.child, -1}, found);
    findPairs({node.child + 1, -1}, found);
    findCrossPairs(node.child, node.child + 1, found);
}

// Пары листьев между двумя ветвями, если в одной из них что-то сдвинулось. Каждую пару листьев находит ровно
// один вызов: у общего предка они лежат в разных детях, и ветви этих детей встречаются здесь один раз.
void ShapeTree::MovedParts::findCrossPairs(int first, int second, StepArray<std::uint64_t>& found) const {
    const Node& firstNode = m_tree.m_nodes[first];
    const Node& secondNode = m_tree.m_nodes[second];
    if ((!m_tree.isMarked(first) && !m_tree.isMarked(second)) || !overlaps(firstNode, secondNode)) return;

    if (firstNode.leaf() && secondNode.leaf()) {
        const int firstPart = firstNode.part();
        const int secondPart = secondNode.part();
        if (m_tree.m_owner[firstPart] != m_tree.m_owner[secondPart] && m_tree.canMeet(firstPart, secondPart))
            found.push_back(std::uint64_t(std::min(firstPart, secondPart)) << 32 |
                            std::uint32_t(std::max(firstPart, secondPart)));
    } else if (firstNode.leaf()) {
        findCrossPairs(first, secondNode.child, found);
        findCrossPairs(first, secondNode.child + 1, found);
    } else if (secondNode.leaf()) {
        findCrossPairs(firstNode.child, second, found);
        findCrossPairs(firstNode.child + 1, second, found);
    } else {
        findCrossPairs(firstNode.child, secondNode.child, found);
        findCrossPairs(firstNode.child, secondNode.child + 1, found);
        findCrossPairs(firstNode.child + 1, secondNode.child, found);
        findCrossPairs(firstNode.child + 1, secondNode.child + 1, found);
    }
}

} // namespace kp
