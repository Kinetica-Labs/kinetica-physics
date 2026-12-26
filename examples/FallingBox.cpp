// Первый пример: куб падает на пол. Показывает весь путь — мир, тела, шаг, чтение результата.

#include <kphysics.hpp>

#include <cstdio>

using namespace kp;

int main() {
    World world; // тяжесть по умолчанию: 9,81 м/с² вниз по оси Y

    // Размеры бруска — половины сторон, м. Плотность 0 — неподвижное тело.
    const Body floor = Body::box({10, 0.5, 10}, 0, {0, -0.5, 0});
    const Body cube = Body::box({0.5, 0.5, 0.5}, 1000, {0, 3, 0});

    world.addBody(floor);
    const BodyId cubeId = world.addBody(cube);

    for (int frame = 0; frame <= 120; ++frame) {
        if (frame % 10 == 0) {
            const Real height = world.body(cubeId).position.y;
            std::printf("t = %.2f с   высота центра куба %.4f м\n", frame / 60.0, height);
        }
        world.step(1.0 / 60);
    }
    return 0; // куб лежит на полу: высота центра 0,5 м
}
