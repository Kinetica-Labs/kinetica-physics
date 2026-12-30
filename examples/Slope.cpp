// Задача главы 4: ящик на горке, трение μ = 0,5. Пока tg α ≤ μ, он стоит, круче — едет с ускорением
// g (sin α − μ cos α). Сколько он проедет за секунду по горке в 26° и в 30°?

#include <kphysics.hpp>

#include <cmath>
#include <cstdio>

using namespace kp;

// Путь ящика вниз по горке за секунду, м.
double slideAfterSecond(double angle) {
    World world;
    const double sine = std::sin(angle), cosine = std::cos(angle);
    const Quaternion tilt{std::cos(angle / 2), 0, 0, std::sin(angle / 2)}; // поворот вокруг оси z

    Body slope = Body::box({3, 0.1, 1}, 0);
    slope.orientation = tilt;
    world.addBody(slope);

    Body crate = Body::box({0.25, 0.25, 0.25}, 400, {-0.35 * sine, 0.35 * cosine, 0}); // стоит на горке: 0,1 + 0,25 м
    crate.orientation = tilt;
    crate.friction = 0.5; // и у горки 0,5: столько же задано по умолчанию
    const BodyId crateId = world.addBody(crate);

    for (int frame = 0; frame < 60; ++frame) world.step(1.0 / 60);
    return (world.body(crateId).position - crate.position).length();
}

int main() {
    const double radiansPerDegree = 3.14159265358979 / 180;
    for (const double degrees : {26.0, 30.0}) {
        const double angle = degrees * radiansPerDegree;
        const double acceleration = std::fmax(0, 9.81 * (std::sin(angle) - 0.5 * std::cos(angle))); // м/с²
        std::printf("горка %.0f°: движок %.4f м, по формуле %.4f м\n", degrees, slideAfterSecond(angle),
                    acceleration / 2);
    }
    return 0;
}
