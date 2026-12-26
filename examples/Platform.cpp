// Тело, движимое извне: плита без массы с заданной скоростью. Силы и удары её не меняют, а ящик стоит на ней, как на
// движущейся опоре. Так же задают двери, конвейеры и захват робота, ведомый программой.

#include <kphysics.hpp>

#include <cstdio>

using namespace kp;

int main() {
    World world;

    Body plate = Body::box({0.5, 0.05, 0.5}, 0, {0, 0.5, 0}); // плотность 0: тело без массы
    plate.drivenVelocity = {0.5, 0, 0};                       // м/с: едет вбок, что бы на ней ни лежало

    const BodyId plateId = world.addBody(plate);
    const BodyId crateId = world.addBody(Body::box({0.2, 0.2, 0.2}, 1000, {0, 0.75, 0}));

    for (int frame = 1; frame <= 120; ++frame) {
        if (frame == 61) world.body(plateId).drivenVelocity = {0, 0.5, 0}; // через секунду плита едет вверх
        world.step(1.0 / 60);

        if (frame % 30 == 0) {
            const Vector3 plateNow = world.body(plateId).position;
            const Vector3 crateNow = world.body(crateId).position;
            std::printf("t = %.1f с   плита (%.3f; %.3f)   ", frame / 60.0, plateNow.x, plateNow.y);
            std::printf("ящик отстал на %.4f м и стоит над плитой на %.4f м\n", plateNow.x - crateNow.x,
                        crateNow.y - plateNow.y);
        }
    }

    // На рывке вбок ящик отстал на v² / 2 μ g = 2,5 см. Рывок вверх — удар: трение удара сняло половину скорости ящика
    // вбок, и вперёд он проехал только 6 мм.
    return 0;
}
