// Взрыв: давление толкает все тела в шаре действия от центра. Чем дальше тело и чем меньше поверхность, которой оно
// обращено к взрыву, тем меньше ему достаётся. Тело, задетое не по центру, закручивается.

#include <kphysics.hpp>

#include <cstdio>
#include <vector>

using namespace kp;

int main() {
    World world;
    world.addBody(Body::box({10, 0.5, 10}, 0, {0, -0.5, 0}));

    std::vector<BodyId> cubes;
    for (const Real distance : {0.5, 1.0, 1.5, 2.0, 2.5})
        cubes.push_back(world.addBody(Body::box({0.1, 0.1, 0.1}, 1000, {distance, 0.1, 0})));

    const Vector3 centre{0, 0.1, 0};
    const Real radius = 2;   // м: дальше взрыв не действует
    const Real impulsePerArea = 1000; // Н·с/м² у самого центра; к границе шара линейно спадает до нуля
    const int touched = applyExplosionForce(world, centre, radius, impulsePerArea);
    std::printf("взрыв задел тел: %d из 5\n", touched);

    for (const BodyId cube : cubes) {
        const Body& body = world.body(cube);
        std::printf("куб в %.1f м от центра получил скорость %.3f м/с\n", body.position.x, body.linearVelocity().x);
    }

    for (int frame = 0; frame < 120; ++frame) world.step(1.0 / 60);

    for (const BodyId cube : cubes)
        std::printf("через 2 с куб %d остановился в x = %.3f м\n", int(cube), world.body(cube).position.x);
    return 0;
}
