// Перенос импульсов касания из прошлого кадра (InheritImpulses.hpp). Главное — carryForce: когда точки площадки
// сменились, прежняя сила (импульс, точка приложения, момент вокруг нормали) раскладывается по новым точкам.
// Точки плоские: все места считаются вдоль двух касательных площадки.

#include "InheritImpulses.hpp"
#include "math/FloatLanes.hpp"
#include "math/Tolerances.hpp"

#include <algorithm>
#include <limits>

namespace kp {
namespace {

struct Planar {
    Real y = 0, z = 0; // м, вдоль касательных площадки
};
inline Planar operator+(Planar a, Planar b) { return {a.y + b.y, a.z + b.z}; }
inline Planar operator-(Planar a, Planar b) { return {a.y - b.y, a.z - b.z}; }
inline Planar operator*(Real s, Planar a) { return {s * a.y, s * a.z}; }

// Четыре точки несут одну и ту же силу бесконечным числом способов: доли можно сдвигать вдоль чередующихся
// площадей треугольников из трёх точек — сумма долей и их центр при этом не меняются. Сдвигает доли так,
// чтобы ни одна не стала отрицательной; false — такого сдвига нет: точка приложения вне многоугольника.
bool shiftToNonNegative(const Planar (&points)[4], Real (&shares)[4]) {
    const auto area = [&](int i, int j, int k) {
        return (points[j].y - points[i].y) * (points[k].z - points[i].z) -
               (points[j].z - points[i].z) * (points[k].y - points[i].y);
    };
    const Real direction[4] = {area(1, 2, 3), -area(0, 2, 3), area(0, 1, 3), -area(0, 1, 2)};

    Real low = -std::numeric_limits<Real>::infinity();
    Real high = -low;
    for (int k = 0; k < 4; ++k) {
        if (direction[k] > 0) low = std::max(low, -shares[k] / direction[k]);
        if (direction[k] < 0) high = std::min(high, -shares[k] / direction[k]);
    }
    if (!(low <= high)) return false;

    const Real shift = std::min(std::max(Real(0), low), high);
    for (int k = 0; k < 4; ++k) shares[k] = std::max(Real(0), shares[k] + shift * direction[k]);
    return true;
}

// Доли силы с точкой приложения centre на точках, где carries: сумма долей — единица, сумма их квадратов —
// наименьшая. Ответ — сколько точек несёт. Решение — среднее 1/count плюс наклон по отклонению точки от их
// среднего положения; у почти лежащих на одной прямой точек матрица разброса вырождена, и наклон берётся по
// псевдообратной.
int leastShares(Planar centre, const Planar (&points)[4], const std::array<bool, 4>& carries, Real (&shares)[4]) {
    constexpr Real kFlat = Real(1e-12); // доля от trace²: определитель меньше — точки лежат на одной прямой
    Planar middle;
    int count = 0;
    for (int k = 0; k < 4; ++k)
        if (carries[k]) {
            ++count;
            middle = middle + points[k];
        }
    middle = Real(1) / count * middle;

    Real yy = 0, yz = 0, zz = 0;
    for (int k = 0; k < 4; ++k) {
        if (!carries[k]) continue;
        const Planar offset = points[k] - middle;
        yy += offset.y * offset.y;
        yz += offset.y * offset.z;
        zz += offset.z * offset.z;
    }
    const Real trace = yy + zz;
    const Real determinant = yy * zz - yz * yz;
    const Planar toCentre = centre - middle;
    Planar slope;
    if (determinant > kFlat * trace * trace)
        slope = {(zz * toCentre.y - yz * toCentre.z) / determinant, (yy * toCentre.z - yz * toCentre.y) / determinant};
    else if (trace > 0)
        slope = {(yy * toCentre.y + yz * toCentre.z) / (trace * trace),
                 (yz * toCentre.y + zz * toCentre.z) / (trace * trace)};

    for (int k = 0; k < 4; ++k) {
        const Planar offset = points[k] - middle;
        shares[k] = carries[k] ? Real(1) / count + slope.y * offset.y + slope.z * offset.z : Real(0);
    }
    return count;
}

// Неотрицательные доли; false — точка приложения дальше thinGap, м, от многоугольника точек: эту силу им не
// передать. Точка с отрицательной долей выбывает, и доли считаются заново.
bool spreadForce(Planar centre, const Planar (&points)[4], std::array<bool, 4> carries, Real thinGap,
                 Real (&shares)[4]) {
    for (;;) {
        const int count = leastShares(centre, points, carries, shares);
        const Real* least = std::min_element(shares, shares + 4);
        if (*least >= 0 || (count == 4 && shiftToNonNegative(points, shares))) break;
        carries[least - shares] = false;
    }
    Planar left = centre;
    for (int k = 0; k < 4; ++k) left = left - shares[k] * points[k];
    return left.y * left.y + left.z * left.z <= thinGap * thinGap;
}

// Вес точки в центре трения площадки: единица до зазора kFullGripGap, к его удвоению — почти ноль. Так же
// точки взвешивает решатель проходов (prepareMasses).
Real gripWeight(Real separation) {
    constexpr Real kFullGripGap = Real(0.02);  // м
    return std::min(Real(1), std::max(kLeastWeight, 2 - separation / kFullGripGap));
}

// Площадка вдоль своих касательных: места точек от центра масс A и центр трения.
struct Footprint {
    Planar points[4], frictionCentre;
};

template<class Place> Footprint footprintOf(const Contact& contact, const Place& place) {
    Footprint footprint;
    Real weights = 0;
    for (int k = 0; k < contact.pointCount; ++k) {
        const Real weight = gripWeight(contact.points[k].separation);
        footprint.points[k] = place(contact.points[k]);
        weights += weight;
        footprint.frictionCentre = footprint.frictionCentre + weight * footprint.points[k];
    }
    footprint.frictionCentre = 1 / weights * footprint.frictionCentre;
    return footprint;
}

// Раскладывает силу по точкам, которые касаются (зазор не больше touching, м); если им это не под силу — по
// всем. false — не передать и всем.
bool spreadOverPoints(const Contact& contact, Planar centre, const Planar (&points)[4], Real thinGap,
                      Real (&shares)[4]) {
    Real lowest = std::numeric_limits<Real>::infinity();
    for (int k = 0; k < contact.pointCount; ++k) lowest = std::min(lowest, Real(contact.points[k].separation));
    const Real touching = std::max(thinGap, lowest + thinGap);

    std::array<bool, 4> isTouching{};
    std::array<bool, 4> all{};
    for (size_t k = 0; k < contact.pointCount; ++k) {
        all[k] = true;
        isTouching[k] = contact.points[k].separation <= touching;
    }
    return spreadForce(centre, points, isTouching, thinGap, shares) ||
           spreadForce(centre, points, all, thinGap, shares);
}

// Толщина касания, м: зазор тоньше неё — касание, и на столько же точка приложения силы может выйти за
// многоугольник точек. Это kThin плеча, как в ConeSystem; плечо берётся у подвижного тела пары, у двух
// подвижных — меньшее.
Real thinGapOf(const Contact& contact) {
    constexpr Real kThin = Real(1e-5);
    float reachA = 0, reachB = 0;
    for (int k = 0; k < contact.pointCount; ++k) {
        reachA = std::max(reachA, length(contact.points[k].armA));
        reachB = std::max(reachB, length(contact.points[k].armB));
    }
    if (!contact.isDynamicA) return kThin * Real(reachB);
    if (!contact.isDynamicB) return kThin * Real(reachA);
    return kThin * Real(std::min(reachA, reachB));
}

// Раскладывает силу прошлого кадра по новым точкам. Точки прошлого кадра берутся посередине между их местами
// на обоих телах, повёрнутыми вместе с телами. Если новым точкам эту силу не передать, у совпавших остаются
// их импульсы: сила не там, где была, закрутила бы лёгкое тело.
void carryForce(Contact& contact, const Contact& previous, const PairMove& move) {
    Real pressed = 0;
    for (const float normal : previous.impulse.normal) pressed += normal;
    const Vector3 n = toReal(contact.normal);
    const Vector3 force = pressed * toReal(previous.normal) + toReal(previous.impulse.tangent);
    const Real total = force.dot(n);
    if (!(pressed > 0) || !(total > 0)) return;

    const Vector3 t1 = tangentOf(n);
    const Vector3 t2 = t1.cross(n);
    const auto planar = [&](Vector3 v) { return Planar{v.dot(t2), v.dot(t1)}; };
    const Footprint before = footprintOf(previous, [&](const PointInput<float>& point) {
        return planar(0.5 * (move.rotationA.rotate(toReal(point.armA)) + move.between +
                             move.rotationB.rotate(toReal(point.armB))));
    });
    const Footprint now = footprintOf(contact,
                                      [&](const PointInput<float>& point) { return planar(toReal(point.armA)); });

    Planar centre; // точка приложения силы
    for (int i = 0; i < previous.pointCount; ++i)
        centre = centre + previous.impulse.normal[i] / pressed * before.points[i];
    Real shares[4] = {};
    if (!spreadOverPoints(contact, centre, now.points, thinGapOf(contact), shares)) return;

    for (size_t k = 0; k < contact.pointCount; ++k) contact.impulse.normal[k] = float(total * shares[k]);
    const Vector3 friction = force - total * n;
    const Planar frictionPlanar = planar(friction);
    const Planar gripShift = before.frictionCentre - now.frictionCentre;
    contact.impulse.tangent = toFloat(friction);
    contact.impulse.twist = float(previous.impulse.twist + gripShift.y * frictionPlanar.z -
                                  gripShift.z * frictionPlanar.y);
}

// Каждая точка берёт импульс той точки прошлого кадра, у которой та же черта фигур.
void copyByFeature(Contact& contact, const Contact& previous) {
    for (size_t i = 0; i < contact.pointCount; ++i)
        for (size_t j = 0; j < previous.pointCount; ++j)
            if (contact.featureIds[i] == previous.featureIds[j]) contact.impulse.normal[i] = previous.impulse.normal[j];
}

// Точка на круглом теле катится, и номер грани под ней ничего не значит: одна была, одна и осталась.
bool rollsOn(const Contact& contact, const Contact& previous) {
    return contact.pointCount == 1 && previous.pointCount == 1 && !(contact.pinnedA && contact.pinnedB);
}

bool samePoints(const Contact& contact, const Contact& previous) {
    int same = 0;
    for (size_t i = 0; i < contact.pointCount; ++i)
        for (size_t j = 0; j < previous.pointCount; ++j) same += contact.featureIds[i] == previous.featureIds[j];
    return same == contact.pointCount && same == previous.pointCount;
}

} // namespace

void inheritImpulses(Contact& contact, const Contact& previous, const PairMove& move) {
    contact.impulse.tangent = previous.impulse.tangent;
    contact.impulse.twist = previous.impulse.twist;
    contact.rollingImpulse = previous.rollingImpulse;
    copyByFeature(contact, previous);
    if (rollsOn(contact, previous))
        contact.impulse.normal = previous.impulse.normal;
    else if (!samePoints(contact, previous))
        carryForce(contact, previous, move);
}

} // namespace kp
