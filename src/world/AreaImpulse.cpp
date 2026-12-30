#include "world/AreaImpulse.hpp"

#include "collision/narrowphase/ClosestPoints.hpp"
#include "collision/shapes/Sphere.hpp"

#include <algorithm>
#include <limits>

namespace kp {
namespace {

// Ближайшая к центру шара действия точка формы и расстояние до неё, м. Центр внутри формы — расстояние ноль, а точкой
// служит её начало осей: взрыв изнутри толкает от себя.
struct Nearest {
    Vector3 point;
    Real distance = std::numeric_limits<Real>::infinity();
};

Nearest nearestPoint(const ConvexShape& shape, const Transform& pose, Vector3 center) {
    const Sphere probe(0);
    const ClosestPoints gap = closestPoints(probe, {center, {}}, shape, pose);
    if (gap.coresOverlap || gap.distance <= 0) return {pose.position, 0};
    return {gap.onB, gap.distance};
}

// Доля импульса на расстоянии distance: (1 − distance / radius)^falloff, за радиусом — ноль.
Real shareAt(Real distance, Real radius, int falloff) {
    if (!(distance < radius)) return 0;
    Real share = 1;
    for (int k = 0; k < falloff; ++k) share *= 1 - distance / radius;
    return share;
}

// push(тело) для каждого подвижного тела говорит, задето ли оно. Спящее просыпается раньше толчка: пока оно спит, оно
// неподвижно.
template<class IsReached, class Push> int pushReached(World& world, const IsReached& isReached, const Push& push) {
    int touched = 0;
    for (size_t i = 0; i < world.bodies().size(); ++i) {
        const Body& body = world.bodies()[i];
        const BodyId id = world.idAt(int(i));
        // В точном шаге у спящего масса снята, но оно подвижно.
        if ((body.hasInfiniteMass() && !world.asleep(id)) || !isReached(body)) continue;
        world.wake(id);
        push(world.body(id));
        ++touched;
    }
    return touched;
}

Real distanceTo(const Body& body, Vector3 center) {
    Real distance = std::numeric_limits<Real>::infinity();
    for (int p = 0; p < body.partCount(); ++p) {
        const Body part = body.part(p);
        if (part.shape) distance = std::min(distance, nearestPoint(*part.shape, part.shapePose(), center).distance);
    }
    return distance;
}

// Импульс взрыва одной части тела.
void explodePart(Body& body, const Body& part, Vector3 center, Real impulsePerArea, Real radius, int falloff) {
    const Transform pose = part.shapePose();
    const Nearest nearest = nearestPoint(*part.shape, pose, center);
    const Real share = shareAt(nearest.distance, radius, falloff);
    const Vector3 away = nearest.point - center;
    const Real length = away.length();
    if (!(share > 0) || !(length > 0)) return; // взрыв точно в середине толкает во все стороны поровну

    const Vector3 direction = (1 / length) * away;
    const Real area = part.shape->shadowArea(pose.orientation.rotateInverse(direction));
    applyImpulse(body, (share * impulsePerArea * area) * direction, nearest.point);
}

} // namespace

int applyExplosionForce(World& world, Vector3 center, Real radius, Real impulsePerArea, int falloff) {
    const auto isReached = [&](const Body& body) { return distanceTo(body, center) < radius; };
    return pushReached(world, isReached, [&](Body& body) {
        for (int p = 0; p < body.partCount(); ++p) {
            const Body part = body.part(p);
            if (part.shape) explodePart(body, part, center, impulsePerArea, radius, falloff);
        }
    });
}

int applyDirectedImpulse(World& world, Vector3 center, Real radius, Vector3 impulse, int falloff) {
    const auto isReached = [&](const Body& body) { return distanceTo(body, center) < radius; };
    return pushReached(world, isReached, [&](Body& body) {
        applyImpulse(body, shareAt(distanceTo(body, center), radius, falloff) * impulse, body.position);
    });
}

} // namespace kp
