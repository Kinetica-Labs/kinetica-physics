// Box3D be8c73189, dynamic_tree.c и broad_phase.c, MIT.

#include <collision/ContactPair.h>
#include <collision/broadphase/ReachBounds.h>
#include <collision/shapes/ConvexHull.h>
#include <dynamics/box_step/ShapeTree.h>

namespace kp::boxstep {
namespace {

constexpr Real kReach = kSpeculation + kContactDistance;

// Запас рамки сверх досягаемости, м: b3ComputeShapeMargin и b3UpdateShapeAABBs (shape.c) — у подвижной части min(0,05; 0,125 · радиус), у
// неподвижной — зазор упреждения.
Real margin(const Body& proxy) { return proxy.isStatic() ? kSpeculation : std::min(Real(0.05), Real(0.125) * proxy.boundingRadius()); }

// Рамка держит часть, пока её точки ушли от позы постройки не дальше запаса (сдвиг плюс дуга поворота).
bool outside(const Transform& pose, const Transform& origin, Real radius, Real slack)
{
    return (pose.position - origin.position).length() + rotationChord(pose.orientation, origin.orientation) * radius > slack;
}

// Граница рамки во float не ближе данной: side — куда наружу.
float outward(Real x, float side)
{
    const float near = float(x);
    return near + side * (near < 0 ? -near : near) * 1.2e-7f;
}

} // namespace

// Рамка по осям мира, как reachBoundsOf. У многогранника — один обход вершин на шесть направлений вместо шести hullSupport, числа те же: у
// оси −l проекция v·(−l) = −(v·l) точно, а у вершин с равной проекцией и значение одно.
Bounds shapeBounds(const Body& proxy, Real padding)
{
    const ConvexHull* hull = proxy.shape->hull();
    if (!hull) {
        const auto support = [&](Vector3 local) { return proxy.shape->support(local); };
        return reachBoundsOf(proxy.position, proxy.orientation, proxy.shape->radius, support, 0, {}, 0, padding, 0);
    }
    const Quaternion& q = proxy.orientation;
    const Vector3 axes[3] = {q.rotateInverse({1, 0, 0}), q.rotateInverse({0, 1, 0}), q.rotateInverse({0, 0, 1})};
    const std::vector<Vector3>& vertices = hull->vertices();
    Real high[3], low[3];
    for (int k = 0; k < 3; ++k) high[k] = low[k] = vertices[0].dot(axes[k]);
    for (size_t i = 1; i < vertices.size(); ++i)
        for (int k = 0; k < 3; ++k) {
            const Real projection = vertices[i].dot(axes[k]);
            high[k] = projection > high[k] ? projection : high[k];
            low[k] = projection < low[k] ? projection : low[k];
        }
    const Real grow = hull->radius + padding;
    return {proxy.position + Vector3{low[0] - grow, low[1] - grow, low[2] - grow}, proxy.position + Vector3{high[0] + grow, high[1] + grow, high[2] + grow}};
}

ShapeTree::Node::Node(const Bounds& box, int link)
    : lower{outward(box.lower.x, -1), outward(box.lower.y, -1), outward(box.lower.z, -1)}, upper{outward(box.upper.x, 1), outward(box.upper.y, 1), outward(box.upper.z, 1)}, child(link)
{
}

void ShapeTree::Node::enclose(const Node& a, const Node& b)
{
    for (int k = 0; k < 3; ++k) lower[k] = a.lower[k] < b.lower[k] ? a.lower[k] : b.lower[k], upper[k] = a.upper[k] > b.upper[k] ? a.upper[k] : b.upper[k];
}

Bounds ShapeTree::box(int shape) const
{
    const Node& node = m_nodes[size_t(m_proxies[size_t(shape)].leaf)];
    return {{node.lower[0], node.lower[1], node.lower[2]}, {node.upper[0], node.upper[1], node.upper[2]}};
}

// b3DynamicTree_MarkProxyMoved. Отмеченный предок — конец пути: выше отметит тот, кто отметил его.
void ShapeTree::mark(int index)
{
    for (; index >= 0 && !marked(index); index = m_nodes[size_t(index)].parent) m_marks[size_t(index)].set.store(1, std::memory_order_relaxed);
}

void ShapeTree::update(int shape, const Body& body)
{
    Proxy& proxy = m_proxies[size_t(shape)];
    if (proxy.leaf < 0 || !body.shape) return;
    const Transform pose{body.position, body.orientation};
    if (!outside(pose, proxy.origin, body.boundingRadius(), proxy.margin)) return;
    proxy.origin = pose, proxy.margin = margin(body);
    Node& leaf = m_nodes[size_t(proxy.leaf)];
    const int parent = leaf.parent;
    leaf = Node(shapeBounds(body, kReach + proxy.margin), ~shape), leaf.parent = parent;
    m_moved[size_t(shape)] = 1, m_movedBody[size_t(m_owner[size_t(shape)])] = 1;
    mark(proxy.leaf);
}

void ShapeTree::reset(const std::vector<Body>& shapes, const std::vector<Pair>& owners)
{
    m_nodes.clear(), m_leaves.clear();
    m_proxies.assign(shapes.size(), {}), m_owner.resize(shapes.size()), m_moved.assign(shapes.size(), 0);
    m_movedBody.assign(owners.empty() ? 0 : size_t(owners.back().first) + 1, 0);
    StepArray<Leaf> leaves;
    leaves.reserve(shapes.size());
    for (size_t i = 0; i < shapes.size(); ++i) {
        const Body& proxy = shapes[i];
        m_owner[i] = owners[i].first;
        if (!proxy.shape) continue;
        m_proxies[i].origin = {proxy.position, proxy.orientation}, m_proxies[i].margin = margin(proxy);
        m_nodes.emplace_back(shapeBounds(proxy, kReach + m_proxies[i].margin), ~int(i)), m_leaves.push_back(1);
        leaves.push_back(leafOf(int(m_nodes.size()) - 1, m_nodes.back(), proxy.isStatic()));
    }
    buildTree(leaves);
    // Первый поиск — по всем парам.
    for (Mark& mark : m_marks) mark.set.store(1, std::memory_order_relaxed);
    std::fill(m_moved.begin(), m_moved.end(), 1), std::fill(m_movedBody.begin(), m_movedBody.end(), 1);
}

bool ShapeTree::refit()
{
    if (m_nodes.size() < 2 || !marked(0)) return false;
    const auto refit = [&](int begin, int end) { // родитель стоит раньше детей
        for (int i = end; i-- > begin;)
            if (Node& node = m_nodes[size_t(i)]; !node.leaf() && marked(i)) node.enclose(m_nodes[size_t(node.child)], m_nodes[size_t(node.child) + 1]);
    };
    refit(m_still, int(m_nodes.size()));
    if (m_split) refit(marked(kMoving + 1) ? 0 : m_still, m_still), refit(0, kMoving + 2);
    return m_stale = true;
}

StepArray<ShapeTree::Work> ShapeTree::work(int leaves) const
{
    StepArray<Work> result, stack;
    stack.push_back({0, -1});
    while (!stack.empty()) {
        const auto [a, b] = stack.back();
        stack.pop_back();
        const Node& one = m_nodes[size_t(a)];
        if (b < 0) {
            if (!marked(a) || one.leaf()) continue;
            if (m_leaves[size_t(a)] <= leaves) result.push_back({a, b});
            else stack.push_back({one.child, one.child + 1}), stack.push_back({one.child + 1, -1}), stack.push_back({one.child, -1});
            continue;
        }
        const Node& other = m_nodes[size_t(b)];
        if ((!marked(a) && !marked(b)) || !meet(one, other)) continue;
        if (m_leaves[size_t(a)] + m_leaves[size_t(b)] <= leaves) result.push_back({a, b});
        else if (m_leaves[size_t(a)] >= m_leaves[size_t(b)]) stack.push_back({one.child + 1, b}), stack.push_back({one.child, b});
        else stack.push_back({a, other.child + 1}), stack.push_back({a, other.child});
    }
    return result;
}

void ShapeTree::collide(Work work, StepArray<std::uint64_t>& found) const
{
    if (work.b >= 0) return cross(work.a, work.b, found);
    const Node& node = m_nodes[size_t(work.a)];
    if (node.leaf() || !marked(work.a)) return;
    collide({node.child, -1}, found);
    collide({node.child + 1, -1}, found);
    cross(node.child, node.child + 1, found);
}

// У двух листьев только одна пара соседних поддеревьев с разными путями к ним.
void ShapeTree::cross(int a, int b, StepArray<std::uint64_t>& found) const
{
    const Node &one = m_nodes[size_t(a)], &other = m_nodes[size_t(b)];
    if ((!marked(a) && !marked(b)) || !meet(one, other)) return;
    if (one.leaf() && other.leaf()) {
        const int p = one.shape(), q = other.shape();
        if (m_owner[size_t(p)] != m_owner[size_t(q)]) found.push_back(std::uint64_t(std::min(p, q)) << 32 | std::uint32_t(std::max(p, q)));
    } else if (one.leaf()) {
        cross(a, other.child, found), cross(a, other.child + 1, found);
    } else if (other.leaf()) {
        cross(one.child, b, found), cross(one.child + 1, b, found);
    } else {
        cross(one.child, other.child, found), cross(one.child, other.child + 1, found);
        cross(one.child + 1, other.child, found), cross(one.child + 1, other.child + 1, found);
    }
}

} // namespace kp::boxstep
