// gpu-round — шары и капсулы массового режима (контакт «ядро плюс радиус», kernels/CubeRoundContacts.h) против точных ответов, на
// том устройстве, что выбрано запуском (карта или KP_DEVICE=cpu). Кадр 1/60 с, 4 подшага, трение 0,6, пол — верх на y = 0.
// Допуски записаны до прогона:
//   шар r = 0,1 м падает с 0,5 м: через 2 с центр на высоте r — 2 мм, скорость меньше 1 см/с;
//   капсула (полуотрезок 0,2 м, r = 0,05 м) лежит плашмя и падает с 0,3 м: через 2 с центр на высоте r — 2 мм, ось горизонтальна
//     (наклон меньше 0,02), вращения нет — 0,05 рад/с (две точки опоры: без них капсула качалась бы на одной);
//   шар на кубе с ребром 0,2 м: центр шара на 0,3 м — 3 мм (пара «многогранник — шар» в обоих порядках кусков);
//   шар над неподвижным шаром, центры на одной вертикали: верхний лежит на 0,3 м — 2 мм (пара двух шаров);
//   капсула вдоль капсулы, лежащей на полу: верхняя на 0,15 м — 3 мм, ось горизонтальна — 0,02 (общий участок — две точки);
//   шар катится с 1 м/с без вращения: проскальзывание кончается за 2 v₀ / 7 μ g = 0,034 с, дальше качение — v = 5 v₀ / 7 = 0,714 м/с
//     — 2 %, без проскальзывания: |v + ω r| / v меньше 1 % — и на жёстких островах, и на пружинах.
//   шар волчком на полу (5 рад/с вокруг вертикали): касание — точка, кручению опереться не на что: через 1 с вращение 5 рад/с — 1 %.
//   путь быстрого тела против неподвижных кусков (sweptShift): пуля r = 0,02 м на 500 м/с в пластину толщиной 2 мм — через 5 кадров
//     центр перед пластиной, x = 0,979 — 5 мм (через 1 с шар, упав на пол, откатывается от пластины); куб с ребром 0,2 м без трения
//     на 30 м/с по полу в стенку толщиной 2 см — через 5 кадров центр на x = 1,89 — 1 см (через 1 с — нет: мягкое касание отпускает
//     куб назад на 0,19 м/с); тот же куб с трением — трение о пол поворачивает его вокруг вертикали — тоже x = 1,89 — 1 см (до отбора
//     незаслонённых точек, patchOf, повёрнутый куб проходил в стенку на 10 см — attempts.jsonl, mass-yawed-cube-wall).
//   пуля r = 0,02 м (0,268 кг) в подвижное тело на x = 2 — куб с ребром 0,2 м (8 кг), стоящий и летящий навстречу на 10 м/с, и
//     пластина толщиной 1 см (2,5 кг) — на 30–500 м/с: через кадры, за которые пуля прошла бы 5 м (не меньше 5), она не дальше
//     центра тела, а импульс вдоль x у пары без трения — импульс пули, 1 % (скорость тел режет Settings::maxSpeed = 400 м/с); мимо
//     куба в 3 см — путь прежний, 1 см.
// Код выхода — число отказов.

#include "Rig.h"

#include <algorithm>
#include <cmath>

using namespace kp;
using kp::gpu::CubeBodies;

namespace {

Quaternion lying() { return Quaternion::fromRotationVector({0, 0, 1.5707963267948966}); } // ось Y капсулы — вдоль X мира

double tilt(const Rig& rig, int body) { return std::fabs(double(rig.orientation(body).rotate({0, 1, 0}).y)); }

void sphereLands() {
    Rig rig(true);
    rig.floor();
    const int ball = rig.add(Body::sphere(0.1, 1000, {0, 0.5, 0}));
    rig.start(), rig.run(120);
    expect("шар на полу: высота центра, м", double(rig.position(ball).y), 0.1, 0.002);
    expect("шар на полу: скорость, м/с", double(rig.velocity(ball).length()), 0, 0.01);
}

void capsuleLands() {
    Rig rig(true);
    rig.floor();
    Body capsule = Body::capsule(0.2, 0.05, 1000, {0, 0.3, 0});
    capsule.orientation = lying();
    const int body = rig.add(capsule);
    rig.start(), rig.run(120);
    expect("капсула плашмя на полу: высота центра, м", double(rig.position(body).y), 0.05, 0.002);
    expect("капсула плашмя на полу: наклон оси", tilt(rig, body), 0, 0.02);
    expect("капсула плашмя на полу: вращение, рад/с", double(rig.spin(body).length()), 0, 0.05);
}

void sphereOnCube() {
    Rig rig(true);
    rig.floor();
    rig.cube({0, 0.1, 0});
    const int ball = rig.add(Body::sphere(0.1, 1000, {0, 0.32, 0}));
    rig.start(), rig.run(120);
    expect("шар на кубе: высота центра, м", double(rig.position(ball).y), 0.3, 0.003);
}

void sphereOnSphere() {
    Rig rig(true);
    rig.floor();
    rig.add(Body::sphere(0.1, 0, {0, 0.1, 0}));
    const int ball = rig.add(Body::sphere(0.1, 1000, {0, 0.32, 0}));
    rig.start(), rig.run(60);
    expect("шар на неподвижном шаре: высота центра, м", double(rig.position(ball).y), 0.3, 0.002);
}

void capsuleOnCapsule() {
    Rig rig(true);
    rig.floor();
    Body lower = Body::capsule(0.2, 0.05, 1000, {0, 0.05, 0}), upper = Body::capsule(0.2, 0.05, 1000, {0, 0.16, 0});
    lower.orientation = upper.orientation = lying();
    rig.add(lower);
    const int top = rig.add(upper);
    rig.start(), rig.run(60);
    expect("капсула вдоль капсулы: высота верхней, м", double(rig.position(top).y), 0.15, 0.003);
    expect("капсула вдоль капсулы: наклон оси верхней", tilt(rig, top), 0, 0.02);
}

void sphereRolls(int rigidPairs, const char* mode) {
    Rig rig(true);
    rig.settings.rigidPairs = rigidPairs;
    rig.floor();
    const int ball = rig.add(Body::sphere(0.1, 1000, {0, 0.1, 0}));
    rig.start().setVelocity(ball, {1, 0, 0}, {});
    rig.run(60);
    const double v = double(rig.velocity(ball).x), slip = std::fabs(v + double(rig.spin(ball).z) * 0.1) / v;
    std::printf("  %s\n", mode);
    expect("шар катится: скорость через 1 с, м/с", v, 5.0 / 7, 0.02 * 5 / 7);
    expect("шар катится: проскальзывание |v + ω r| / v", slip, 0, 0.01);
}

void sphereSpins() {
    Rig rig(true);
    rig.floor();
    const int ball = rig.add(Body::sphere(0.1, 1000, {0, 0.1, 0}));
    rig.start().setVelocity(ball, {}, {0, 5, 0});
    rig.run(60);
    expect("шар волчком: вращение через 1 с, рад/с", double(rig.spin(ball).y), 5, 0.05);
}

// Тело быстрее, чем сетка ищет пары за кадр, встаёт у неподвижного куска на пути, удар принимает следующий кадр.
void fastBodiesStop() {
    Rig bullet(true);
    bullet.floor(), bullet.add(Body::box({0.001, 0.5, 0.5}, 0, {1, 0.5, 0}));
    const int ball = bullet.add(Body::sphere(0.02, 8000, {-1, 0.5, 0}));
    bullet.start().setVelocity(ball, {500, 0, 0}, {});
    bullet.run(5);
    expect("пуля 500 м/с в пластину 2 мм: центр через 5 кадров, x, м", double(bullet.position(ball).x), 0.979, 0.005);
    Rig wall(true);
    wall.floor(), wall.add(Body::box({0.01, 0.5, 0.5}, 0, {2, 0.5, 0}));
    const int cube = wall.cube({0, 0.1, 0});
    wall.bodies[size_t(cube)].friction = 0;
    wall.start().setVelocity(cube, {30, 0, 0}, {});
    wall.run(5);
    expect("куб без трения 30 м/с в стенку 2 см: центр через 5 кадров, x, м", double(wall.position(cube).x), 1.89, 0.01);
    Rig turned(true);
    turned.floor(), turned.add(Body::box({0.01, 0.5, 0.5}, 0, {2, 0.5, 0}));
    const int spun = turned.cube({0, 0.1, 0});
    turned.start().setVelocity(spun, {30, 0, 0}, {});
    turned.run(5);
    expect("куб с трением 30 м/с в стенку 2 см (повёрнут трением): центр через 5 кадров, x, м", double(turned.position(spun).x), 1.89, 0.01);
}

// Быстрое тело против подвижного (половины размеров half, скорость навстречу back): тело не пропускает пулю и получает её импульс.
void bulletHitsMovingBody(double speed, Vector3 half, double back) {
    Rig rig(true);
    rig.floor();
    const int target = rig.add(Body::box(half, 1000, {2, half.y, 0}));
    const int ball = rig.add(Body::sphere(0.02, 8000, {0, 0.1, 0}));
    rig.bodies[size_t(target)].friction = rig.bodies[size_t(ball)].friction = 0; // импульс вдоль x меняет только удар
    CubeBodies& bodies = rig.start();
    bodies.setVelocity(ball, {Real(speed), 0, 0}, {}), bodies.setVelocity(target, {Real(-back), 0, 0}, {});
    rig.run(std::max(5, int(5 / speed * 60)));
    const double ballMass = 8000 * 4.0 / 3 * 3.14159265358979 * 8e-6, targetMass = 8000 * double(half.x * half.y * half.z);
    const double start = ballMass * std::min(speed, double(rig.settings.maxSpeed)), incoming = targetMass * back;
    const double momentum = (ballMass * double(rig.velocity(ball).x) + targetMass * double(rig.velocity(target).x) + incoming) / start;
    std::printf("  пуля %g м/с, тело толщиной %g м навстречу %g м/с: пуля x = %.3f, тело x = %.3f м\n", speed, 2 * double(half.x), back,
                double(rig.position(ball).x), double(rig.position(target).x));
    expect("пуля дальше центра тела (0 — нет)", rig.position(ball).x > rig.position(target).x, 0, 0.5);
    expect("импульс пары вдоль x сверх встречного, доля импульса пули", momentum, 1, 0.01);
}

// Пуля в 3 см над кубом: путь не укорачивается.
void bulletPassesBy() {
    Rig rig(false);
    rig.cube({2, 0.1, 0});
    const int ball = rig.add(Body::sphere(0.02, 8000, {0, 0.25, 0}));
    rig.start().setVelocity(ball, {120, 0, 0}, {});
    rig.run(5);
    expect("пуля 120 м/с мимо куба: x через 5 кадров, м", double(rig.position(ball).x), 10, 0.01);
}

} // namespace

int main() {
    sphereLands(), capsuleLands(), sphereOnCube(), sphereOnSphere(), capsuleOnCapsule(), sphereRolls(64, "жёсткие острова"), sphereRolls(0, "пружины"), sphereSpins(), fastBodiesStop();
    for (const double speed : {30.0, 60.0, 120.0, 500.0}) bulletHitsMovingBody(speed, {0.1, 0.1, 0.1}, 0), bulletHitsMovingBody(speed, {0.1, 0.1, 0.1}, 10);
    bulletHitsMovingBody(500, {0.005, 0.25, 0.25}, 0), bulletPassesBy();
    std::printf("шары и капсулы массового режима: проверок %d, отказов %d\n", kp::test::checks, kp::test::failures);
    return kp::test::failures;
}
