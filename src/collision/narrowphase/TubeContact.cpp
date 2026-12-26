#include "TubeContact.hpp"

#include <algorithm>

namespace kp {
namespace {

// Точка оси трубки upper над трубкой lower: точки на двух поверхностях и зазор — расстояние между
// осями без радиусов. Первая точка ответа — на lower.
ContactPoint above(const Tube& lower, const Tube& upper, Vector3 onAxis, std::uint32_t id) {
    const Vector3 nearest = lower.centre + lower.axis.dot(onAxis - lower.centre) * lower.axis;
    const Real distance = (onAxis - nearest).length();
    const Vector3 away = (1 / distance) * (onAxis - nearest);
    return {nearest + lower.radius * away, onAxis - upper.radius * away, distance - lower.radius - upper.radius, id};
}

// Часть оси трубки tube, лежащая над трубкой lower, — общий участок вдоль её оси. false, если
// такой части нет.
bool overlapOf(const Tube& tube, const Tube& lower, Vector3& from, Vector3& to) {
    const Vector3 start = tube.centre - tube.halfLength * tube.axis;
    const Vector3 along = (2 * tube.halfLength) * tube.axis;
    const Real s0 = lower.axis.dot(start - lower.centre);
    const Real rate = lower.axis.dot(along);
    if (abs(rate) < kOnBoundary) return false; // оси скрещиваются под прямым углом: общего участка нет
    const Real t0 = (-lower.halfLength - s0) / rate;
    const Real t1 = (lower.halfLength - s0) / rate;
    const Real enter = std::max(Real(0), std::min(t0, t1));
    const Real leave = std::min(Real(1), std::max(t0, t1));
    if (enter > leave) return false;
    from = start + enter * along;
    to = start + leave * along;
    return true;
}

} // namespace

ContactManifold TubeContact::along(const ContactManifold& single, const Tube& a, const Tube& b, Real margin,
                                   Real touching, std::uint32_t firstId) {
    Vector3 from, to;
    if (!overlapOf(b, a, from, to)) return single;
    const ContactPoint found[] = {single.points[0], above(a, b, from, firstId), above(a, b, to, firstId + 1)};
    // Если касаются оба конца общего участка, трубки лежат вдоль друг друга, и ближайшая точка —
    // случайная точка между концами: площадку задают концы.
    const bool lying = found[1].separation <= touching && found[2].separation <= touching;
    ContactCandidates candidates;
    // Ни одна точка контакта не бывает ближе ближайших точек тел. Цилиндр, упёртый кромкой под
    // 45°, считался трубкой, и концы «общего участка» получали зазор −7 см; выталкивание по ним
    // подбрасывало тело вверх на каждом отрезке, и оно никогда не долетало до второго.
    for (std::uint32_t i = lying ? 1 : 0; i < 3; ++i)
        if (i == 0 || (found[i].separation <= margin && found[i].separation >= found[0].separation - kOnBoundary))
            candidates.push_back({found[i].onA, found[i].separation, i});
    ContactManifold manifold;
    manifold.normal = single.normal;
    manifold.roundA = single.roundA;
    manifold.roundB = single.roundB;
    manifold.faceOnB = single.faceOnB;
    for (const ContactCandidate& kept : orderedCandidates(candidates, touching)) manifold.add(found[kept.id]);
    return manifold;
}

} // namespace kp
