#include "collision/ContactPair.hpp"

#include "collision/narrowphase/ClosestPoints.hpp"
#include "collision/narrowphase/WideHullAxes.hpp"
#include "collision/narrowphase/HullClip.hpp"
#include "collision/narrowphase/HullVsHullAlgorithm.hpp"
#include "collision/narrowphase/NarrowPhaseAlgorithm.hpp"
#include "collision/narrowphase/Sat.hpp"

#include <algorithm>

namespace kp {

Real forcedSpeedGain(const Body& body, Real h) {
    const Vector3 inverse = body.mass.inverseInertia;
    const Real spin = body.shape ? std::max({inverse.x, inverse.y, inverse.z}) * body.boundingRadius() : Real(0);
    return (body.mass.inverseMass * body.force.length() + spin * body.torque.length()) * h;
}

Real maxPointSpeed(const Body& body) {
    if (body.hasInfiniteMass())
        return isDriven(body) ? body.drivenVelocity.length() +
                                    body.drivenSpin.length() * (body.shape ? body.boundingRadius() : Real(0))
                              : Real(0);
    const Real moving = body.linearVelocity().length();
    if (!body.shape) return moving;
    const Vector3 inverse = body.mass.inverseInertia;
    const Real momentum = body.angularMomentum.length();
    // Первая оценка: угловая скорость не больше |L| / наименьший момент инерции, а точка не дальше
    // охватывающего радиуса.
    const Real round = momentum * std::max({inverse.x, inverse.y, inverse.z}) * body.boundingRadius();
    if (body.placed) return moving + round; // форма стоит не в осях тела: оценка по главным осям к ней не относится
    // Вторая — по главным осям. Скорость точки от вращения — |ω × r|, и она не больше
    // Σ |ωₖ| ρₖ, где ρₖ — расстояние точки от оси k, а ωₖ = Lₖ / Iₖ. Составляющие L в осях тела
    // меняются с прецессией, но их сумма квадратов равна |L|², поэтому сумма не больше
    // |L| √Σ (ρₖ / Iₖ)². У вытянутого тела быстрое вращение возможно только вокруг длинной оси, а
    // от неё точки близко: у стержня эта оценка на порядок точнее первой.
    const ConvexShape& shape = *body.shape;
    const Vector3 e = shape.coreExtents() + Vector3{shape.radius, shape.radius, shape.radius};
    const Real x = sqrt(e.y * e.y + e.z * e.z) * inverse.x;
    const Real y = sqrt(e.x * e.x + e.z * e.z) * inverse.y;
    const Real z = sqrt(e.x * e.x + e.y * e.y) * inverse.z;
    const Real axial = momentum * sqrt(x * x + y * y + z * z);
    return moving + std::min(round, axial);
}

namespace {

// Точки контакта пары — способом, который зависит от вида форм (NarrowPhaseAlgorithm).
ContactManifold manifoldOf(const Body& a, const Body& b, const ClosestPoints& gap, Real margin, Real boundary) {
    return NarrowPhaseAlgorithm::between(*a.shape, *b.shape)
        .collide(*a.shape, a.shapePose(), *b.shape, b.shapePose(), gap, margin, boundary);
}

// Верхняя граница сближения за h: из полного пути убирается только вклад
// переноса, который заведомо не уменьшает текущий зазор вдоль n.
Real reachableAlong(const Body& a, const Body& b, Vector3 n, Real reach, Real h) {
    const Vector3 va = a.linearVelocity();
    const Vector3 vb = b.linearVelocity();
    const Real closing = std::max(Real(0), n.dot(va - vb));
    return std::max(Real(0), reach - h * (va.length() + vb.length() - closing));
}

// Грань неподвижной части заменяет полупространство, когда и тело, и его проекция
// целиком за остальными гранями. Радиус и путь за интервал даны в метрах.
const ConvexHull::Face* exposedPlane(const ConvexHull& fixed, Vector3 centre, Real radius) {
    const ConvexHull::Face* closest = nullptr;
    Real height = -std::numeric_limits<Real>::infinity();
    for (const auto& face : fixed.faces()) {
        const Real d = face.normal.dot(centre) - face.offset;
        if (d > height) {
            height = d;
            closest = &face;
        }
    }
    if (!closest || closest->internal || height < 0) return nullptr;
    const Vector3 projected = centre - height * closest->normal;
    for (const auto& other : fixed.faces()) {
        if (&other == closest) continue;
        if (std::max(other.normal.dot(centre), other.normal.dot(projected)) + radius >= other.offset) return nullptr;
    }
    return closest;
}

// В пределах такой грани ограничения всех вершин эквивалентны непроникновению
// выпуклой оболочки в плоскость. Идентификатор вершины совпадает с HullClip.
template<bool adjacent> void verticesOnPlane(ContactManifold& patch, const ConvexHull& shape, const Transform& pose,
                                             Vector3 local, Real height, Real margin) {
    const auto add = [&](size_t i) {
        const Vector3 vertex = shape.vertices()[i];
        const Real gap = height + local.dot(vertex);
        if constexpr (adjacent) {
            if (gap > margin) return;
        }
        const Vector3 at = pose.point(vertex);
        const auto id = static_cast<std::uint32_t>(i);
        if (patch.faceOnB)
            patch.add({at, at + gap * patch.normal, gap, 0x40000000u | id});
        else
            patch.add({at - gap * patch.normal, at, gap, id});
    };
    if constexpr (adjacent) {
        for (size_t i = 0; i < shape.vertices().size(); ++i) add(i);
    } else {
        const HullView hull = viewOf(shape);
        const int f = clip::incidentPolygon(hull, hull.vertices, local, [&](int i) { return hull.faces[i].normal; });
        if (f >= 0)
            for (int i : shape.faces()[f].loop) add(size_t(i));
    }
}

template<bool adjacent> bool againstPlane(const Body& a, const Body& b, Real reach, Real band, Real witnessTime,
                                          FarBound* far, std::optional<ContactPair>& answer) {
    if (a.hasInfiniteMass() == b.hasInfiniteMass()) return false;
    const Body& fixed = a.hasInfiniteMass() ? a : b;
    const Body& moving = a.hasInfiniteMass() ? b : a;
    const auto* reference = fixed.shape->hull();
    const auto* incident = moving.shape->hull();
    if (!reference || !incident || hasSeams(*reference) || hasSeams(*incident) || reference->radius != 0 ||
        incident->radius != 0)
        return false;
    const Transform base = fixed.shapePose();
    const Transform pose = moving.shapePose();
    const Vector3 centre = base.localPoint(pose.position);
    const auto* face = exposedPlane(*reference, centre, incident->boundingRadius() + reach + kContactDistance);
    if (!face) return false;
    const Vector3 normal = base.direction(face->normal);
    const Vector3 local = pose.localDirection(normal);
    const Real height = face->normal.dot(centre) - face->offset;
    const Real gap = height + local.dot(incident->support(-local));
    if (gap > reach + kContactDistance) {
        if (far) *far = {gap, {}};
        return true;
    }
    Real margin = kContactDistance + std::min(reach, band);
    if (witnessTime > 0 && gap > margin) {
        const Vector3 fromA = b.hasInfiniteMass() ? -normal : normal;
        margin = kContactDistance + reachableAlong(a, b, fromA, reach, witnessTime);
        if (gap > margin) return true;
    }
    ContactPair& pair = answer.emplace();
    pair.reach = reach;
    pair.distance = std::max(Real(0), gap);
    pair.manifold.onFace = true;
    pair.manifold.faceOnB = b.hasInfiniteMass();
    pair.manifold.normal = b.hasInfiniteMass() ? -normal : normal;
    if (gap <= margin) verticesOnPlane<adjacent>(pair.manifold, *incident, pose, local, height, margin);
    return true;
}

bool hasSeams(const Body& b) { return b.shape->hull() && hasSeams(*b.shape->hull()); }

} // namespace

Real overlapDepth(const Body& a, const Body& b) { return -separationOf(a, b).distance; }

Separation separationOf(const Body& a, const Body& b) {
    const ConvexHull* hullA = a.shape->hull();
    const ConvexHull* hullB = b.shape->hull();
    if (hullA && hullB) {
        const SeparatingAxis axis = findSeparatingAxis(*hullA, a.shapePose(), *hullB, b.shapePose());
        // Тело вошло в призму рельефа: глубина меряется от её наружной грани, а не от боковой,
        // через которую оно «вошло» на шве между призмами.
        if (axis.separation < 0) {
            const TransformedHull inWorldA(*hullA, a.shapePose());
            const TransformedHull inWorldB(*hullB, b.shapePose());
            if (const auto outer = sat::outerFaceAxis(inWorldA.view, inWorldB.view))
                return {outer->separation, outer->normal};
        }
        return {axis.separation, axis.normal};
    }
    const ClosestPoints gap = closestPoints(*a.shape, a.shapePose(), *b.shape, b.shapePose());
    if (!gap.coresOverlap) return {gap.distance, gap.normal};
    if (!hullA && !hullB) {
        const Vector3 between = b.shapePose().position - a.shapePose().position;
        return {-(a.shape->radius + b.shape->radius + 2 * kOverlap),
                between.length() > 0 ? (1 / between.length()) * between : Vector3{0, 1, 0}};
    }
    const ContactManifold manifold = manifoldOf(a, b, gap, 0, kOnBoundary);
    Real depth = 0;
    for (int i = 0; i < manifold.count; ++i) depth = std::max(depth, -manifold.points[i].separation);
    return {-depth, manifold.normal};
}

Real gapAlong(const Body& a, const Body& b, Vector3 n) {
    const Vector3 onA = a.shapePose().point(a.shape->support(a.shapePose().localDirection(n)));
    const Vector3 onB = b.shapePose().point(b.shape->support(b.shapePose().localDirection(-1 * n)));
    return n.dot(onB - onA) - a.shape->radius - b.shape->radius;
}

std::optional<ContactPair> examinePair(const Body& a, const Body& b, Vector3 gravity, Real h, Real boundary) {
    if (!a.shape || !b.shape || (a.hasInfiniteMass() && b.hasInfiniteMass())) return std::nullopt;
    return examinePairWithin(
        a, b,
        approachReach(maxPointSpeed(a) + forcedSpeedGain(a, h), maxPointSpeed(b) + forcedSpeedGain(b, h), gravity, h),
        boundary);
}

Real sphereGap(const Body& a, const Body& b) {
    return (b.shapePose().position - a.shapePose().position).length() - a.shape->boundingRadius() - b.shape->boundingRadius();
}

bool spheresApart(const Body& a, const Body& b, Real reach) { return sphereGap(a, b) > reach + kContactDistance; }

std::optional<ContactPair> examinePairWithin(const Body& a, const Body& b, Real reach, Real boundary,
                                             FarBound* separated, Real band) {
    return examinePairWithin(a, b, reach, boundary, separated, band, 0);
}

// Свидетель разделённых тел: одна пара ближайших точек вместо площадки.
static void addWitness(ContactManifold& manifold, const Body& a, const Body& b, const ClosestPoints& gap) {
    manifold.normal = gap.normal;
    manifold.roundA = a.shape->radius;
    manifold.roundB = b.shape->radius;
    manifold.add({gap.onA, gap.onB, gap.distance, kSeparatedWitness});
}

static bool areSharpHulls(const Body& a, const Body& b) {
    return a.shape->hull() && b.shape->hull() && a.shape->radius == 0 && b.shape->radius == 0;
}

template<bool adjacent> static std::optional<ContactPair> examineWithin(const Body& a, const Body& b, Real reach,
                                                                        Real boundary, FarBound* separated, Real band,
                                                                        Real witnessTime,
                                                                        SimplexCache* simplex = nullptr) {
    if (!a.shape || !b.shape || (a.hasInfiniteMass() && b.hasInfiniteMass())) return std::nullopt;
    if (spheresApart(a, b, reach)) return std::nullopt;

    std::optional<ContactPair> plane;
    if (band > 0 && againstPlane<adjacent>(a, b, reach, band, witnessTime, separated, plane)) return plane;

    const ClosestPoints gap = closestPoints(*a.shape, a.shapePose(), *b.shape, b.shapePose(), reach + kContactDistance, simplex);
    const Real distance = gap.coresOverlap ? 0 : gap.distance;
    if (gap.beyond || distance > reach + kContactDistance) {
        // у beyond distance — доказанная нижняя граница
        if (separated)
            *separated = gap.beyond ? FarBound{distance, gap.axis} : FarBound{distance - gjk::kBeyondMargin, {}};
        return std::nullopt;
    }

    ContactPair pair;
    pair.distance = distance;
    pair.reach = reach;
    if (witnessTime > 0 && distance > kContactDistance && !hasSeams(a) && !hasSeams(b)) {
        if (distance > reachableAlong(a, b, gap.normal, reach, witnessTime) + kContactDistance) return std::nullopt;
        addWitness(pair.manifold, a, b, gap);
        return pair;
    }
    // Расстояние формы не меньше зазора лучшей оси: за полосой точек нет, и поиск оси (SAT) не нужен —
    // Box3D так же не строит площадку дальше b3_speculativeDistance (convex_manifold.c:1132, 1313).
    const Real margin = kContactDistance + (band > 0 ? std::min(reach, band) : reach);
    if (band > 0 && distance > margin) {
        pair.manifold.normal = gap.normal; // ось пустой пары для проверки сближения до сдвига
        return pair;
    }
    if (!adjacent && areSharpHulls(a, b))
        pair.manifold = HullVsHullAlgorithm::incidentPatch(*a.shape, a.shapePose(), *b.shape, b.shapePose(), gap, margin,
                                                           boundary);
    else
        pair.manifold = manifoldOf(a, b, gap, margin, boundary);
    if (band > 0 && pair.manifold.count == 0 && !gap.coresOverlap) pair.manifold.normal = gap.normal;
    return pair;
}

std::optional<ContactPair> examinePairWithin(const Body& a, const Body& b, Real reach, Real boundary,
                                             FarBound* separated, Real band, Real witnessTime) {
    return examineWithin<true>(a, b, reach, boundary, separated, band, witnessTime);
}

// Зазор вдоль оси прошлого кадра, как у Box3D (be8c73189, convex_manifold.c:1295–1451). Работа идёт в осях A, relative —
// поза B в них. У грани зазор — от её плоскости до самой глубокой вершины другого тела; у пары рёбер, а без памяти у
// линии центров, — между опорными вершинами обоих тел. Нет и оси — зазор −∞.
static FarBound priorSeparation(const SeparatingAxisCache& prior, const ConvexHull& a, const ConvexHull& b,
                                const Transform& relative) {
    const auto supportOfA = [&](Vector3 direction) {
        return hullSupport(a.vertices().data(), int(a.vertices().size()), direction);
    };
    const auto supportOfB = [&](Vector3 direction) {
        return hullSupport(b.vertices().data(), int(b.vertices().size()), relative.localDirection(direction));
    };
    if (prior.holdsFaceOfA(int(a.faces().size()))) {
        const auto& face = a.faces()[size_t(prior.featureA)];
        const Vector3 deepest = relative.point(supportOfB(-face.normal));
        return {face.normal.dot(deepest) - face.offset, -face.normal};
    }
    if (prior.holdsFaceOfB(int(b.faces().size()))) {
        const auto& face = b.faces()[size_t(prior.featureB)];
        const Vector3 normal = relative.direction(face.normal);
        const Vector3 deepest = relative.localPoint(supportOfA(-normal));
        return {face.normal.dot(deepest) - face.offset, normal};
    }

    Vector3 axis = relative.position;
    if (prior.holdsEdges(int(a.edges().size()), int(b.edges().size()))) {
        const auto edgeA = a.edges()[size_t(prior.featureA)];
        const auto edgeB = b.edges()[size_t(prior.featureB)];
        const Vector3 alongA = a.vertices()[size_t(edgeA.head)] - a.vertices()[size_t(edgeA.tail)];
        const Vector3 alongB = relative.direction(b.vertices()[size_t(edgeB.head)] - b.vertices()[size_t(edgeB.tail)]);
        const Vector3 across = alongA.cross(alongB);
        constexpr Real kParallelSineSquare = Real(1e-12); // sin² угла между рёбрами: при меньшем общей нормали нет
        if (across.lengthSquare() > kParallelSineSquare * alongA.lengthSquare() * alongB.lengthSquare())
            axis = across.dot(relative.position) < 0 ? -across : across;
    }
    const Real length = axis.length();
    if (!(length > 0)) return {-std::numeric_limits<Real>::infinity(), {}};
    const Vector3 normal = (1 / length) * axis;
    return {normal.dot(relative.point(supportOfB(-normal)) - supportOfA(normal)), -normal};
}

Real PairMotion::needed(Vector3 n) const {
    // доля сдвига поперёк оси, которую поворот оси за кадр может обратить в сближение
    constexpr Real kTurned = Real(0.5);
    const Real along = -n.dot(shift);
    return restingGap + rotationShift + std::max(Real(0), along + kTurned * (shift.length() - along));
}

std::optional<ContactPair> examineIncidentPair(const Body& a, const Body& b, Real reach, Real boundary,
                                               FarBound* separated, Real band, SeparatingAxisCache* axisCache,
                                               SimplexCache* simplex, const PairMotion* motion) {
    if (!a.shape || !b.shape || (a.hasInfiniteMass() && b.hasInfiniteMass())) return std::nullopt;
    const auto* hullA = a.shape->hull();
    const auto* hullB = b.shape->hull();
    if (!hullA || !hullB || hullA->outerFace >= 0 || hullB->outerFace >= 0 || hullA->radius || hullB->radius ||
        band <= 0 || reach != band) {
        return examineWithin<false>(a, b, reach, boundary, separated, band, 0, simplex);
    }
    // Для двух острых оболочек Box3D строит площадку сразу по SAT
    // (b3CollideHullsAtWidth). К полосе в м добавляется запас касания.
    std::optional<ContactPair> plane;
    if (againstPlane<false>(a, b, reach, band, 0, separated, plane)) return plane;
    band += kContactDistance;
    const auto poseA = a.shapePose();
    const auto poseB = b.shapePose();
    SeparatingAxisCache empty;
    auto& prior = axisCache ? *axisCache : empty;
    const auto apart = [&](Real distance, Vector3 n) {
        return motion && distance > motion->needed(poseA.direction(n)) + kContactDistance;
    };
    if (const FarBound far = priorSeparation(prior, *hullA, *hullB, poseA.relative(poseB)); 
        far.distance > band || apart(far.distance, -far.axis)) {
        if (separated) *separated = far;
        return std::nullopt;
    }
    SeparatingAxis best;
    ContactPair pair;
    pair.manifold = HullVsHullAlgorithm::incidentPatch(*hullA, poseA, *hullB, poseB, band, best, prior);
    prior.save(best);
    if (best.separation > band || apart(best.separation, best.normal)) {
        if (separated) *separated = {best.separation, -best.normal};
        return std::nullopt;
    }
    pair.reach = reach;
    pair.distance = std::max(Real(0), best.separation);
    return pair;
}

std::optional<ContactPair> examinePair(const std::vector<Body>& bodies, int i, int j, Vector3 gravity, Real h,
                                       Real boundary) {
    std::optional<ContactPair> pair = examinePair(bodies[i], bodies[j], gravity, h, boundary);
    if (pair) {
        pair->a = i;
        pair->b = j;
    }
    return pair;
}

} // namespace kp
