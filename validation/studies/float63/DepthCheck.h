#pragma once
// Контроль одной пары выпуклых частей без отсева рёбер и поиска локального экстремума.
#include <body/Body.h>
#include <algorithm>
#include <limits>

namespace depth {
using namespace kp;

struct Polyhedron {
    std::vector<Vector3> points, normals, directions;
    explicit Polyhedron(const Body& part) {
        const ConvexHull* hull = part.shape->hull();
        if (!hull || hull->radius != 0) std::exit(6);
        const Transform pose = part.pose();
        for (Vector3 v : hull->vertices()) points.push_back(pose.point(v));
        for (const auto& face : hull->faces()) normals.push_back(pose.direction(face.normal));
        for (const auto& edge : hull->edges()) directions.push_back(points[size_t(edge.head)] - points[size_t(edge.tail)]);
    }

    Real support(Vector3 axis) const {
        Real best = -std::numeric_limits<Real>::infinity();
        for (Vector3 p : points) best = std::max(best, p.dot(axis));
        return best;
    }
};

// Минимальный выход из взаимного проникновения (м) по нормалям граней и
// попарным векторным произведениям рёбер. Для каждой оси берём оба направления.
inline Real direct(const Body& left, const Body& right) {
    const Polyhedron a(left), b(right);
    Real best = std::numeric_limits<Real>::infinity();
    const auto test = [&](Vector3 axis) {
        const Real length = axis.length();
        if (length == 0) return;
        const Vector3 u = (1 / length) * axis;
        best = std::min({best, a.support(u) + b.support(-u), a.support(-u) + b.support(u)});
    };
    for (Vector3 n : a.normals) test(n);
    for (Vector3 n : b.normals) test(n);
    for (Vector3 u : a.directions) for (Vector3 v : b.directions) test(u.cross(v));
    return best;
}
} // namespace depth
