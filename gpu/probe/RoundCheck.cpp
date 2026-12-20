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
// Код выхода — число отказов.

#include "Rig.h"

#include <cmath>

using namespace kp;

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

} // namespace

int main() {
    sphereLands(), capsuleLands(), sphereOnCube(), sphereOnSphere(), capsuleOnCapsule(), sphereRolls(64, "жёсткие острова"), sphereRolls(0, "пружины"), sphereSpins();
    std::printf("шары и капсулы массового режима: проверок %d, отказов %d\n", kp::test::checks, kp::test::failures);
    return kp::test::failures;
}
