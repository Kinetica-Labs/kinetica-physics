// Повторное использование площадки касания: пока пара тел почти не сдвинулась друг относительно друга, точки
// прошлого кадра переносятся с телами, и дорогой поиск касания не нужен (как enableContactRecycling у Box3D).

#include "Recycle.h"

#include <algorithm>

namespace kp::boxstep {
namespace {

constexpr Real kRecycleDistance = Real(0.05); // м, 10 линейных допусков Box3D
// Поворот тела, рад, после которого площадка с неподвижной опорой ищется заново. Перенесённая площадка держит прежние
// плечи, и опора наклонённого тела уезжает внутрь от ребра: костяшка домино встаёт обратно. Касания тел друг с другом
// переносятся, как у Box3D, — на них держится столбик.
constexpr Real kStaticRecycleTurn = Real(0.01);

// Квадрат синуса половины угла поворота q.
Real halfTurnSquare(Quaternion q) { return q.x * q.x + q.y * q.y + q.z * q.z; }

bool samePlacement(Transform a, Transform b)
{
    return (a.position - b.position).lengthSquare() == 0 && a.orientation.w == b.orientation.w &&
           a.orientation.x == b.orientation.x && a.orientation.y == b.orientation.y && a.orientation.z == b.orientation.z;
}

Transform placementOf(const Body& body, int part)
{
    if (body.parts) return (*body.parts)[size_t(part)].placement;
    return body.placed ? body.placement : Transform{};
}

const ConvexShape* shapeOf(const Body& body, int part)
{
    return body.parts ? (*body.parts)[size_t(part)].shape.get() : body.shape.get();
}

// Многогранник касается своей точкой; шар, капсула и бок цилиндра катятся, и точка касания по ним бежит.
bool pinsContactPoint(const ConvexShape& shape, Quaternion orientation, Vector3 normal)
{
    const ShapeKind kind = shape.data().kind;
    if (kind == ShapeKind::Hull) return true;
    return kind == ShapeKind::Cylinder && std::abs(orientation.rotate({0, 1, 0}).dot(normal)) > Real(0.7);
}

} // namespace

// Точки площадки, перенесённые в нынешние позы тел. Зазор точки — прошлый плюс сближение тел вдоль нормали.
// gaps задан — нужны только зазоры, точки не строятся.
bool RecycledContacts::recover(size_t index, const PairFinder::Key& key, ContactPair& out, std::array<Real, 4>* gaps) const
{
    if (index == m_memories.size() || m_memories[index].key != key) return false;
    const ContactMemory& memory = m_memories[index];
    const ManifoldAnchors& anchors = memory.anchors;
    const Body& a = m_bodies[key[0]];
    const Body& b = m_bodies[key[1]];
    if (!sameShapes(anchors, a, b, key)) return false;
    if (!anchors.reference.fits(a, b, m_extents[key[0]], m_extents[key[1]], kRecycleDistance)) return false;

    const auto turnA = a.orientation * anchors.reference.turnA.conjugate();
    const auto turnB = b.orientation * anchors.reference.turnB.conjugate();
    const Real limit = Real(0.25) * kStaticRecycleTurn * kStaticRecycleTurn;
    if ((a.isStatic() || b.isStatic()) && std::max(halfTurnSquare(turnA), halfTurnSquare(turnB)) > limit) return false;
    const Vector3 centerOffset = b.position - a.position;
    out.a = key[0], out.b = key[1], out.partA = key[2], out.partB = key[3], out.recycledIndex = int(index);
    out.manifold.normal = anchors.normal;
    Real least = std::numeric_limits<Real>::infinity();
    for (int i = 0; i < memory.count; ++i) {
        const auto armA = turnA.rotate(anchors.a[i]), armB = turnB.rotate(anchors.b[i]);
        const Real gap = anchors.gap[i] + (centerOffset + (armB - armA)).dot(anchors.normal);
        if (gaps) {
            (*gaps)[i] = gap;
        } else {
            const Vector3 half = (0.5 * anchors.gap[i]) * anchors.normal;
            out.manifold.add({a.position + armA - half, b.position + armB + half, gap, memory.features[i]});
        }
        least = std::min(least, gap);
    }
    out.distance = std::max(Real(0), least);
    return true;
}

bool RecycledContacts::sameShapes(const ManifoldAnchors& anchors, const Body& a, const Body& b, const PairFinder::Key& key)
{
    const auto* shapeA = shapeOf(a, key[2]);
    const auto* shapeB = shapeOf(b, key[3]);
    return shapeA && shapeB && anchors.shapeA == shapeA && anchors.shapeB == shapeB && anchors.radiusA == shapeA->radius &&
           anchors.radiusB == shapeB->radius && samePlacement(anchors.placementA, placementOf(a, key[2])) &&
           samePlacement(anchors.placementB, placementOf(b, key[3]));
}

void RecycledContacts::remember(ManifoldAnchors& anchors, const Body& a, const Body& b, const ContactPair& pair)
{
    anchors.normal = pair.manifold.normal;
    anchors.reference = RelativePose::of(a, b);
    anchors.shapeA = shapeOf(a, pair.partA);
    anchors.shapeB = shapeOf(b, pair.partB);
    anchors.radiusA = anchors.shapeA->radius;
    anchors.radiusB = anchors.shapeB->radius;
    anchors.placementA = placementOf(a, pair.partA);
    anchors.placementB = placementOf(b, pair.partB);
    anchors.pinnedA = pinsContactPoint(*anchors.shapeA, a.orientation * anchors.placementA.orientation, anchors.normal);
    anchors.pinnedB = pinsContactPoint(*anchors.shapeB, b.orientation * anchors.placementB.orientation, anchors.normal);
}

} // namespace kp::boxstep
