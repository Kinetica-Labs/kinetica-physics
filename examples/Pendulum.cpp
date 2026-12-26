// Маятник на шарнире: стержень качается вокруг оси на своём верхнем конце. Период малых колебаний
//
//   T = 2π √(I / m g d),
//
// где I — момент инерции вокруг оси шарнира, d — расстояние от неё до центра масс.

#include <kphysics.hpp>

#include <cstdio>

using namespace kp;

namespace {

constexpr Real kHalfLength = 0.5; // м
constexpr Real kHalfWidth = 0.02; // м
constexpr Real kGravity = 9.81;   // м/с²

Real expectedPeriod(const Body& rod) {
    const Real mass = 1 / rod.mass.inverseMass;
    const Real ownInertia = 1 / rod.mass.inverseInertia.z;
    const Real inertia = ownInertia + mass * kHalfLength * kHalfLength; // теорема Штейнера
    return 2 * kPi * kp::sqrt(inertia / (mass * kGravity * kHalfLength));
}

} // namespace

int main() {
    World world;
    const Vector3 pivot{0, 2, 0};
    const Vector3 rodCentre = pivot - Vector3{0, kHalfLength, 0};

    const BodyId support = world.addBody(Body::box({0.05, 0.05, 0.05}, 0, pivot));
    const BodyId rod = world.addBody(Body::box({kHalfWidth, kHalfLength, kHalfWidth}, 1000, rodCentre));
    const HingeJoint& hinge = addHinge(world, support, rod, pivot, {0, 0, 1});

    // Лёгкий толчок: 0,05 рад/с вокруг оси шарнира.
    Body& body = world.body(rod);
    body.angularMomentum = {0, 0, Real(0.05) / body.mass.inverseInertia.z};

    Real previousAngle = coordinate(world, hinge);
    Real previousCrossing = -1;

    for (int frame = 1; frame <= 3000; ++frame) { // 5 с: три полных колебания
        world.step(1.0 / 600);
        const Real angle = coordinate(world, hinge);

        const bool crossedBottom = previousAngle < 0 && angle >= 0; // каждый раз в одну и ту же сторону
        if (crossedBottom) {
            const Real crossing = (frame - angle / (angle - previousAngle)) / 600;
            if (previousCrossing >= 0)
                std::printf("период %.5f с, по формуле %.5f с\n", crossing - previousCrossing, expectedPeriod(body));
            previousCrossing = crossing;
        }
        previousAngle = angle;
    }
    return 0;
}
