#pragma once
// Часть тела в начале кадра: всё, что нужно проверке пары. Самого тела проверка не читает. Три строки кэша.

#include "math/Transform.hpp"
#include "math/Vector3.hpp"

namespace kp {
class ConvexHull;
struct Facet;
} // namespace kp

namespace kp {

// Форма части: выпуклое ядро и скругление радиусом roundingRadius, м. Ядро — одно из двух:
//   оболочка hull; у оболочки призмы рельефа есть ещё её треугольник facet (collision/shapes/Facet.hpp);
//   тело вращения вокруг оси y: отрезок полудлиной halfLength (у шара ноль), вокруг него цилиндр радиуса
//   coreRadius (у шара и капсулы ноль), м.
struct PartCore {
    const ConvexHull* hull = nullptr;
    const Facet* facet = nullptr;
    Real halfLength = 0, coreRadius = 0, roundingRadius = 0;
    bool operator==(const PartCore& other) const {
        return hull == other.hull && facet == other.facet && halfLength == other.halfLength &&
               coreRadius == other.coreRadius && roundingRadius == other.roundingRadius;
    }
};

struct alignas(64) PlacedPart {
    Vector3 centre, axes[3]; // центр части и её оси, мир
    Vector3 halfExtents;     // полуразмеры бруска, м; ноль — часть не брусок
    Vector3 arm;             // от центра масс тела к центру части, м, оси мира
    Vector3 shift;           // сдвиг тела за кадр по его скорости, м
    Real rotationShift = 0;  // наибольший сдвиг точек тела от поворота за кадр, м
    Real boundingRadius = 0; // радиус охватывающего шара, м
    bool isFixed = false;    // тело без массы стоит на месте
    bool isFast = false;     // за кадр тело проходит больше половины своей меньшей стороны
    bool compound = false;   // часть составного тела
    // Грани неподвижного бруска, которые целиком закрывает неподвижный сосед (SealedFaces.hpp): бит 2 k + 1 —
    // положительная сторона оси k, бит 2 k — отрицательная, как номера граней ConvexHull::box. Закрытая грань — не
    // поверхность.
    unsigned char sealed = 0;

    bool isBox() const { return halfExtents.x > 0; }
    bool isFaceSealed(int face) const { return face < 6 && (sealed >> face & 1); }
    bool isSealed(int axis, bool isPositive) const { return isFaceSealed(2 * axis + isPositive); }
    Real halfExtent(int axis) const {
        if (axis == 0) return halfExtents.x;
        return axis == 1 ? halfExtents.y : halfExtents.z;
    }

    void setAxes(const Transform& pose) {
        axes[0] = pose.direction({1, 0, 0});
        axes[1] = pose.direction({0, 1, 0});
        axes[2] = pose.direction({0, 0, 1});
    }

    // Вектор из осей мира — в оси части и обратно.
    Vector3 toOwnAxes(Vector3 v) const { return {axes[0].dot(v), axes[1].dot(v), axes[2].dot(v)}; }
    Vector3 toWorldAxes(Vector3 v) const { return v.x * axes[0] + v.y * axes[1] + v.z * axes[2]; }

    // Докуда брусок с осями boxAxes достаёт от своего центра вдоль n, м.
    Real reach(const Vector3 (&boxAxes)[3], Vector3 n) const {
        return halfExtents.x * abs(boxAxes[0].dot(n)) + halfExtents.y * abs(boxAxes[1].dot(n)) +
               halfExtents.z * abs(boxAxes[2].dot(n));
    }

    // Полуразмеры рамки по осям мира, м: у бруска с осями boxAxes — точные, у прочих — по охватывающему шару.
    Vector3 boundsHalfExtents(const Vector3 (&boxAxes)[3]) const {
        if (!isBox()) return {boundingRadius, boundingRadius, boundingRadius};
        const auto extentAlong = [&](Real x, Real y, Real z) {
            return halfExtents.x * abs(x) + halfExtents.y * abs(y) + halfExtents.z * abs(z);
        };
        return {extentAlong(boxAxes[0].x, boxAxes[1].x, boxAxes[2].x),
                extentAlong(boxAxes[0].y, boxAxes[1].y, boxAxes[2].y),
                extentAlong(boxAxes[0].z, boxAxes[1].z, boxAxes[2].z)};
    }
};
static_assert(sizeof(PlacedPart) == 192);

} // namespace kp
