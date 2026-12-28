// Три способа посчитать падение мяча по кадрам и сам движок рядом. Тяжесть для простоты 10 м/с², кадр — целая секунда:
// чем длиннее кадр, тем виднее ошибка. Точный ответ — g t² / 2: 5, 20 и 45 метров.
// Объяснение — docs/0-newton-and-euler.md.

#include <kphysics.hpp>

#include <cstdio>

using namespace kp;

namespace {

constexpr double kGravity = 10; // м/с²

struct Ball {
    double fallen = 0; // м
    double speed = 0;  // м/с
};

// Явный Эйлер: сначала сдвинуть со старой скоростью, потом разогнать.
Ball moveThenPush(Ball ball, double time) {
    ball.fallen += time * ball.speed;
    ball.speed += time * kGravity;
    return ball;
}

// Полунеявный Эйлер: сначала разогнать, потом сдвинуть с новой скоростью.
Ball pushThenMove(Ball ball, double time) {
    ball.speed += time * kGravity;
    ball.fallen += time * ball.speed;
    return ball;
}

// Две половинки: полтолчка, полёт, полтолчка.
Ball halfPushes(Ball ball, double time) {
    ball.speed += time / 2 * kGravity;
    ball.fallen += time * ball.speed;
    ball.speed += time / 2 * kGravity;
    return ball;
}

} // namespace

int main() {
    Ball late, early, middle;
    World world;
    world.gravity = {0, -kGravity, 0};
    const BodyId ball = world.addBody(Body::sphere(0.1, 1000));

    for (int second = 1; second <= 3; ++second) {
        late = moveThenPush(late, 1);
        early = pushThenMove(early, 1);
        middle = halfPushes(middle, 1);
        world.step(1);
        const double engine = -world.body(ball).position.y;
        std::printf("%d с: явный %.0f, полунеявный %.0f, две половинки %.0f, движок %.0f м\n", second, late.fallen,
                    early.fallen, middle.fallen, engine);
    }
    return 0;
}
