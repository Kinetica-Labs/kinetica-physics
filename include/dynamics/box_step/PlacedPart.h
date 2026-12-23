#pragma once
// Часть тела в начале кадра — всё, что нужно проверке пары: само тело при ней не читается. Три строки кэша.

#include <math/Vector3.h>

namespace kp {
class ConvexHull;
struct Facet;
}

namespace kp::boxstep {

// Форма части: оболочка — у призмы рельефа с её треугольником — или тело вращения вокруг оси y: отрезок полудлины half (у шара ноль), вокруг
// него цилиндр радиуса rim и скругление skin, м.
struct PartCore {
    const ConvexHull* hull = nullptr;
    const Facet* facet = nullptr;
    Real half = 0, rim = 0, skin = 0;
    bool operator==(const PartCore& o) const { return hull == o.hull && facet == o.facet && half == o.half && rim == o.rim && skin == o.skin; }
};

struct alignas(64) PlacedPart {
    Vector3 centre, axes[3];          // мир
    Vector3 half;                     // полуразмеры бруска, м; ноль — часть не брусок
    Vector3 arm;                      // от центра масс тела к центру части, м, оси мира
    Vector3 shift;                    // сдвиг тела за кадр по его скорости, м
    Real turn = 0;                    // наибольший сдвиг точек тела от поворота за кадр, м
    Real radius = 0;                  // охватывающего шара, м
    bool fixed = false, fast = false; // тело без массы стоит; тело за кадр проходит больше половины своей меньшей стороны
    bool compound = false;            // кусок составного тела

    bool isBox() const { return half.x > 0; }
    // Докуда брусок с осями turned достаёт от своего центра вдоль n, м.
    Real reach(const Vector3 (&turned)[3], Vector3 n) const { return half.x * abs(turned[0].dot(n)) + half.y * abs(turned[1].dot(n)) + half.z * abs(turned[2].dot(n)); }
    // Полуразмеры рамки по осям мира, м: у бруска с осями turned — точные, у прочих — охватывающий шар.
    Vector3 frame(const Vector3 (&turned)[3]) const
    {
        if (!isBox()) return {radius, radius, radius};
        const auto along = [&](Real x, Real y, Real z) { return half.x * abs(x) + half.y * abs(y) + half.z * abs(z); };
        return {along(turned[0].x, turned[1].x, turned[2].x), along(turned[0].y, turned[1].y, turned[2].y), along(turned[0].z, turned[1].z, turned[2].z)};
    }
};
static_assert(sizeof(PlacedPart) == 192);

} // namespace kp::boxstep
