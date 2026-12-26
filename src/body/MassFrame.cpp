#include "body/MassFrame.hpp"

#include "body/PrincipalAxes.hpp"

namespace kp {
namespace {

// Интегралы по объёму тела единичной плотности.
struct VolumeIntegrals {
    Real volume = 0;
    Vector3 moment;      // ∫ x dV
    Real second[3][3]{}; // ∫ x xᵀ dV

    // Тетраэдр с вершиной в начале координат. Его объём V = a · (b × c) / 6, центр — (a + b + c) / 4,
    // а ∫ x xᵀ dV = V / 20 · (a aᵀ + b bᵀ + c cᵀ + s sᵀ), где s = a + b + c.
    void addTetrahedron(Vector3 a, Vector3 b, Vector3 c) {
        const Real v = a.dot(b.cross(c)) / 6;
        volume += v;
        moment += (v / 4) * (a + b + c);
        for (Vector3 p : {a, b, c, a + b + c}) {
            const Real x[3] = {p.x, p.y, p.z};
            for (int row = 0; row < 3; ++row)
                for (int column = 0; column < 3; ++column) second[row][column] += v / 20 * x[row] * x[column];
        }
    }
};

// Каждая грань веером разбивается на треугольники, треугольник с началом координат — тетраэдр.
VolumeIntegrals integrate(const ConvexHull& hull) {
    VolumeIntegrals result;
    for (const ConvexHull::Face& face : hull.faces()) {
        const Vector3 first = hull.vertices()[face.loop[0]];
        for (size_t i = 1; i + 1 < face.loop.size(); ++i)
            result.addTetrahedron(first, hull.vertices()[face.loop[i]], hull.vertices()[face.loop[i + 1]]);
    }
    return result;
}

// Главные оси тензора инерции I = tr(S) E − S, где S — интеграл x xᵀ, перенесённый в центр масс.
PrincipalAxes principalAxes(const VolumeIntegrals& body, Vector3 centre) {
    const Real c[3] = {centre.x, centre.y, centre.z};
    Real second[3][3];
    Real trace = 0;
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column)
            second[row][column] = body.second[row][column] - body.volume * c[row] * c[column];
        trace += second[row][row];
    }

    Real inertia[3][3];
    for (int row = 0; row < 3; ++row)
        for (int column = 0; column < 3; ++column)
            inertia[row][column] = (row == column ? trace : Real(0)) - second[row][column];
    return PrincipalAxes::of(inertia);
}

} // namespace

MassFrame MassFrame::of(const ConvexHull& hull, Real density) {
    const VolumeIntegrals body = integrate(hull);
    const Vector3 centre = (1 / body.volume) * body.moment;
    const PrincipalAxes axes = principalAxes(body, centre);

    MassFrame result{{}, {centre, axes.orientation}, body.volume};
    if (density > 0) {
        const Vector3 moments = axes.moments;
        result.mass.inverseMass = 1 / (density * body.volume);
        result.mass.inverseInertia = {1 / (density * moments.x), 1 / (density * moments.y), 1 / (density * moments.z)};
    }
    return result;
}

} // namespace kp
