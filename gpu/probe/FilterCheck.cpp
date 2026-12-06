// gpu-filter — фильтр столкновений в массовом режиме (CubeSystem), на том устройстве, что выбрано запуском (карта или
// KP_DEVICE=cpu). Те же случаи, что у процессорного шага (tests/DynamicsTests.cpp, collisionFilter): два куба с ребром 1 м,
// поставленные один в другой (центры в 0,6 м), без тяжести. Без фильтра они расталкиваются — между центрами больше 0,9 м;
// из одной группы, или когда один пропускает метку другого, — стоят, как стояли (скоростей нет: допуск 1e-6 м). Куб
// группы 3 с ребром 0,4 м падает на пол без группы и ложится: высота центра 0,2 м, допуск 10 мм (мягкий контакт проседает).
// Код выхода — число отказов.

#include "CubeSystem.h"
#include "../../tests/Check.h"

#include <cmath>
#include <cstdint>

using kp::Body;
using kp::gpu::CubeSystem;

namespace {

// Расстояние между центрами двух кубов через 30 кадров без тяжести.
double overlapped(int groupA, int groupB, std::uint64_t marksB, std::uint64_t ignoresA) {
    Body a = Body::box({0.5, 0.5, 0.5}, 1000, {0, 0.5, 0}), b = Body::box({0.5, 0.5, 0.5}, 1000, {0.6, 0.5, 0});
    a.filter.group = groupA, b.filter.group = groupB, b.filter.marks = marksB, a.filter.ignores = ignoresA;
    CubeSystem::Settings settings;
    settings.gravity[1] = 0, settings.substeps = 8;
    CubeSystem cubes({a, b}, settings);
    for (int frame = 0; frame < 30; ++frame) cubes.step(1.0f / 60);
    const auto s = cubes.states();
    return std::hypot(double(s[1].position[0] - s[0].position[0]), double(s[1].position[1] - s[0].position[1]), double(s[1].position[2] - s[0].position[2]));
}

// Высота центра куба своей группы через 120 кадров над полом без группы.
double restingHeight() {
    Body floor = Body::box({5, 0.5, 5}, 0, {0, -0.5, 0}), link = Body::box({0.2, 0.2, 0.2}, 1000, {0, 1, 0});
    link.filter.group = 3;
    CubeSystem::Settings settings;
    settings.substeps = 8;
    CubeSystem cubes({floor, link}, settings);
    for (int frame = 0; frame < 120; ++frame) cubes.step(1.0f / 60);
    return double(cubes.states()[1].position[1]);
}

} // namespace

int main() {
    CHECK(overlapped(0, 0, 0, 0) > 0.9, "кубы без фильтра не растолкались: между центрами %.4f м", overlapped(0, 0, 0, 0));
    CHECK(std::abs(overlapped(1, 1, 0, 0) - 0.6) < 1e-6, "кубы одной группы сдвинулись: между центрами %.7f м", overlapped(1, 1, 0, 0));
    CHECK(std::abs(overlapped(0, 0, 0b10, 0b10) - 0.6) < 1e-6, "куб не пропустил метку другого: между центрами %.7f м", overlapped(0, 0, 0b10, 0b10));
    CHECK(overlapped(1, 2, 0b10, 0b01) > 0.9, "кубы разных групп с непересекающимися метками не растолкались: %.4f м", overlapped(1, 2, 0b10, 0b01));
    CHECK(std::abs(restingHeight() - 0.2) < 0.01, "куб своей группы не лёг на пол: высота центра %.4f м", restingHeight());
    std::printf("фильтр массового режима: проверок %d, отказов %d\n", kp::test::checks, kp::test::failures);
    return kp::test::failures;
}
