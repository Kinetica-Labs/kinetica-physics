#include "collision/SceneQuery.hpp"

#include "collision/narrowphase/ClosestPoints.hpp"
#include "collision/shapes/Sphere.hpp"

namespace kp {
namespace {

constexpr Real kTouch = Real(1e-7); // м: ближе этого формы считаются коснувшимися
constexpr int kMaxCastSteps = 64;

// Шар с центром centre и радиусом radius лежит на пути луча не дальше reach.
bool nearRay(Vector3 origin, Vector3 unit, Real reach, Vector3 centre, Real radius) {
    const Vector3 to = centre - origin;
    const Real along = std::max(Real(0), std::min(reach, to.dot(unit)));
    return (to - along * unit).dot(to - along * unit) <= radius * radius;
}

// Форма mover едет вдоль unit из позы from к неподвижной форме. Шаг: ближайшие точки и нормаль между ними задают
// плоскость, за которой форма лежит целиком, и до этой плоскости на пути касания нет. Каждый шаг доводит mover до
// плоскости; у многогранников шагов не больше числа граней на пути, у гладкой формы расстояние убывает квадратично.
// Луч — та же задача: едет точка.
bool castOnShape(const ConvexShape& mover, const Transform& from, const ConvexShape& shape, const Transform& pose,
                 Vector3 unit, Real reach, CastHit& hit) {
    Real t = 0;
    Vector3 entryNormal = -unit;
    for (int step = 0; step < kMaxCastSteps; ++step) {
        const Transform now{from.position + t * unit, from.orientation};
        const ClosestPoints closest = closestPoints(mover, now, shape, pose);
        if (closest.coresOverlap || closest.distance <= kTouch) {
            const Real size = shape.boundingRadius() + mover.boundingRadius();
            const bool isNormalLost = closest.coresOverlap || closest.distance <= 64 * kEpsilon * size;
            hit.distance = t;
            hit.point = closest.coresOverlap ? now.position : closest.onB;
            hit.normal = isNormalLost ? entryNormal : -closest.normal;
            return true;
        }
        const Real approach = closest.normal.dot(unit);
        if (approach <= 0) return false; // едет вдоль плоскости или от неё
        entryNormal = -closest.normal;   // при точном попадании разность ближайших точек уже равна нулю
        t += closest.distance / approach;
        if (t > reach) return false;
    }
    return false;
}

// Тело, на которое смотрит запрос: у него есть форма, оно не датчик и не excluded, и фильтр excluded его не пропускает.
bool isSeen(const Body& body, const Body* excluded) {
    return body.shape && !body.filter.isSensor && &body != excluded &&
           (!excluded || matches(excluded->filter, body.filter));
}

// Касается ли тела форма shape в позе pose. Охватывающие шары отвергают далёкие тела и части до поиска расстояния.
bool isOverlapped(const Body& body, const ConvexShape& shape, const Transform& pose) {
    const auto isNear = [&](Vector3 centre, Real radius) {
        const Real reach = radius + shape.boundingRadius();
        return (centre - pose.position).lengthSquare() <= reach * reach;
    };
    if (!isNear(body.position, body.boundingRadius())) return false;
    for (int p = 0; p < body.partCount(); ++p) {
        const Body part = body.part(p);
        const Transform place = part.shapePose();
        if (!isNear(place.position, part.shape->boundingRadius())) continue;
        const ClosestPoints closest = closestPoints(shape, pose, *part.shape, place, 2 * kTouch);
        if (closest.coresOverlap || closest.distance <= kTouch) return true;
    }
    return false;
}

} // namespace

CastHit castRay(const std::vector<Body>& bodies, const Ray& ray, const Body* excluded) {
    CastHit hit = castShape(bodies, Sphere(0), {}, ray, excluded);
    if (hit) hit.point = ray.origin + (hit.distance / ray.direction.length()) * ray.direction;
    return hit;
}

CastHit castShape(const std::vector<Body>& bodies, const ConvexShape& shape, Quaternion orientation, const Ray& path,
                  const Body* excluded) {
    const Vector3 unit = (1 / path.direction.length()) * path.direction;
    const Real size = shape.boundingRadius();
    Real reach = path.reach;
    CastHit nearest;
    for (size_t index = 0; index < bodies.size(); ++index) {
        const Body& body = bodies[index];
        if (!isSeen(body, excluded) || !nearRay(path.origin, unit, reach, body.position, body.boundingRadius() + size))
            continue;
        for (int p = 0; p < body.partCount(); ++p) {
            const Body piece = body.part(p);
            const Transform pose = piece.shapePose();
            CastHit hit;
            if (!nearRay(path.origin, unit, reach, pose.position, piece.shape->boundingRadius() + size) ||
                !castOnShape(shape, {path.origin, orientation}, *piece.shape, pose, unit, reach, hit))
                continue;
            hit.body = int(index);
            hit.part = p;
            nearest = hit;
            reach = hit.distance;
        }
    }
    return nearest;
}

std::vector<int> overlapShape(const std::vector<Body>& bodies, const ConvexShape& shape, const Transform& pose,
                              const Body* excluded) {
    std::vector<int> found;
    for (size_t index = 0; index < bodies.size(); ++index)
        if (isSeen(bodies[index], excluded) && isOverlapped(bodies[index], shape, pose)) found.push_back(int(index));
    return found;
}

} // namespace kp
