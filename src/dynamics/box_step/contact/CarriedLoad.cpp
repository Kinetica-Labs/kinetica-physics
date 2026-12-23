#include "CarriedLoad.h"
#include "../lanes/ContactMath.h"

#include <algorithm>
#include <limits>

namespace kp::boxstep {
namespace {

struct Planar {
    Real y = 0, z = 0; // м, вдоль касательных площадки
};
inline Planar operator+(Planar a, Planar b) { return {a.y + b.y, a.z + b.z}; }
inline Planar operator-(Planar a, Planar b) { return {a.y - b.y, a.z - b.z}; }
inline Planar operator*(Real s, Planar a) { return {s * a.y, s * a.z}; }

// Четыре точки несут одну и ту же силу бесконечным числом способов: доли сдвигаются вдоль чередующихся площадей треугольников. false —
// неотрицательных долей нет: точка приложения вне многоугольника.
bool balanceShares(const Planar (&at)[4], Real (&part)[4])
{
    const auto area = [&](int i, int j, int k) { return (at[j].y - at[i].y) * (at[k].z - at[i].z) - (at[j].z - at[i].z) * (at[k].y - at[i].y); };
    const Real free[4] = {area(1, 2, 3), -area(0, 2, 3), area(0, 1, 3), -area(0, 1, 2)};
    Real low = -std::numeric_limits<Real>::infinity(), high = -low;
    for (int k = 0; k < 4; ++k) {
        if (free[k] > 0) low = std::max(low, -part[k] / free[k]);
        if (free[k] < 0) high = std::min(high, -part[k] / free[k]);
    }
    if (!(low <= high)) return false;
    const Real shift = std::min(std::max(Real(0), low), high);
    for (int k = 0; k < 4; ++k) part[k] = std::max(Real(0), part[k] + shift * free[k]);
    return true;
}

// Доли силы с точкой приложения centre на точках at, где holds: наименьшие по квадрату. Ответ — сколько точек несёт.
int leastShares(Planar centre, const Planar (&at)[4], const std::array<bool, 4>& holds, Real (&part)[4])
{
    constexpr Real kFlat = Real(1e-12); // доля: точки на одной прямой
    Planar middle;
    int count = 0;
    for (int k = 0; k < 4; ++k)
        if (holds[size_t(k)]) ++count, middle = middle + at[k];
    middle = Real(1) / count * middle;
    Real yy = 0, yz = 0, zz = 0;
    for (int k = 0; k < 4; ++k) {
        if (!holds[size_t(k)]) continue;
        const Planar p = at[k] - middle;
        yy += p.y * p.y, yz += p.y * p.z, zz += p.z * p.z;
    }
    const Real trace = yy + zz, determinant = yy * zz - yz * yz;
    const Planar to = centre - middle;
    Planar slope;
    if (determinant > kFlat * trace * trace) slope = {(zz * to.y - yz * to.z) / determinant, (yy * to.z - yz * to.y) / determinant};
    else if (trace > 0) slope = {(yy * to.y + yz * to.z) / (trace * trace), (yz * to.y + zz * to.z) / (trace * trace)};
    for (int k = 0; k < 4; ++k) {
        const Planar p = at[k] - middle;
        part[k] = holds[size_t(k)] ? Real(1) / count + slope.y * p.y + slope.z * p.z : Real(0);
    }
    return count;
}

// Неотрицательные доли; false — точка приложения дальше thin, м, от многоугольника точек: эту силу им не передать.
bool spreadForce(Planar centre, const Planar (&at)[4], std::array<bool, 4> holds, Real thin, Real (&part)[4])
{
    for (;;) {
        const int count = leastShares(centre, at, holds, part);
        const Real* least = std::min_element(part, part + 4);
        if (*least >= 0 || (count == 4 && balanceShares(at, part))) break;
        holds[size_t(least - part)] = false;
    }
    Planar left = centre;
    for (int k = 0; k < 4; ++k) left = left - part[k] * at[k];
    return left.y * left.y + left.z * left.z <= thin * thin;
}

// Вес точки в центре трения площадки — как у пачек (prepareMasses).
Real gripWeight(Real gap) { return std::min(Real(1), std::max(Real(1e-10), 2 - gap / Real(0.02))); }

// Площадка вдоль своих касательных: места точек от центра масс A и центр трения.
struct Footprint {
    Planar at[4], grip;
};
template<class Place> Footprint footprintOf(const Contact& contact, const Place& place)
{
    Footprint print;
    Real weights = 0;
    for (int k = 0; k < contact.count; ++k) {
        const Real weight = gripWeight(contact.points[size_t(k)].separation);
        print.at[k] = place(contact.points[size_t(k)]);
        weights += weight, print.grip = print.grip + weight * print.at[k];
    }
    print.grip = 1 / weights * print.grip;
    return print;
}

// Несут силу точки, которые касаются (зазор не больше touching, м), а если те не могут — все.
bool sharesOf(const Contact& contact, Planar centre, const Planar (&at)[4], Real thin, Real (&part)[4])
{
    Real least = std::numeric_limits<Real>::infinity();
    for (int k = 0; k < contact.count; ++k) least = std::min(least, Real(contact.points[size_t(k)].separation));
    const Real touching = std::max(thin, least + thin);
    std::array<bool, 4> touch{}, all{};
    for (size_t k = 0; k < contact.count; ++k) all[k] = true, touch[k] = contact.points[k].separation <= touching;
    return spreadForce(centre, at, touch, thin, part) || spreadForce(centre, at, all, thin, part);
}

// Зазор тоньше этой доли плеча — касание (ConeSolver): плечо — у подвижного тела пары, у двух — меньшее.
Real thinOf(const Contact& contact)
{
    constexpr Real kThin = Real(1e-5);
    float reachA = 0, reachB = 0;
    for (int k = 0; k < contact.count; ++k)
        reachA = std::max(reachA, length(contact.points[size_t(k)].a)), reachB = std::max(reachB, length(contact.points[size_t(k)].b));
    return kThin * Real(!contact.dynamicA ? reachB : !contact.dynamicB ? reachA : std::min(reachA, reachB));
}

// Точки прошлого кадра — посередине между их местами на обоих телах. Новым точкам эту силу не передать — у совпавших остаются их
// импульсы: сила не там, где была, закрутила бы лёгкое тело.
void carryLoad(Contact& contact, const Contact& before, const PairMove& move)
{
    Real pressed = 0;
    for (const float normal : before.load.normal) pressed += normal;
    const Vector3 n = real(contact.normal), force = pressed * real(before.normal) + real(before.load.tangent);
    const Real total = force.dot(n);
    if (!(pressed > 0) || !(total > 0)) return;
    const Vector3 t1 = tangentOf(n), t2 = t1.cross(n);
    const auto planar = [&](Vector3 v) { return Planar{v.dot(t2), v.dot(t1)}; };
    const Footprint old = footprintOf(before, [&](const PointInput<float>& p) {
        return planar(0.5 * (move.turnA.rotate(real(p.a)) + move.between + move.turnB.rotate(real(p.b))));
    });
    const Footprint now = footprintOf(contact, [&](const PointInput<float>& p) { return planar(real(p.a)); });
    Planar centre; // точка приложения силы
    for (int i = 0; i < before.count; ++i) centre = centre + before.load.normal[size_t(i)] / pressed * old.at[i];
    Real part[4] = {};
    if (!sharesOf(contact, centre, now.at, thinOf(contact), part)) return;
    for (size_t k = 0; k < contact.count; ++k) contact.load.normal[k] = float(total * part[k]);
    const Vector3 rub = force - total * n;
    const Planar along = planar(rub), lever = old.grip - now.grip;
    contact.load.tangent = narrow(rub), contact.load.twist = float(before.load.twist + lever.y * along.z - lever.z * along.y);
}

// Точка на круглом теле катится, и номер грани под ней ничего не значит: одна была, одна и осталась.
bool rollsOn(const Contact& contact, const Contact& before)
{
    return contact.count == 1 && before.count == 1 && !(contact.pinnedA && contact.pinnedB);
}

bool samePoints(const Contact& contact, const Contact& before)
{
    int same = 0;
    for (size_t i = 0; i < contact.count; ++i)
        for (size_t j = 0; j < before.count; ++j) same += contact.features[i] == before.features[j];
    return same == contact.count && same == before.count;
}

} // namespace

void inheritLoad(Contact& contact, const Contact& before, const PairMove& move)
{
    contact.load.tangent = before.load.tangent, contact.load.twist = before.load.twist, contact.rolling = before.rolling;
    for (size_t i = 0; i < contact.count; ++i)
        for (size_t j = 0; j < before.count; ++j)
            if (contact.features[i] == before.features[j]) contact.load.normal[i] = before.load.normal[j];
    if (rollsOn(contact, before)) contact.load.normal = before.load.normal;
    else if (!samePoints(contact, before)) carryLoad(contact, before, move);
}

} // namespace kp::boxstep
