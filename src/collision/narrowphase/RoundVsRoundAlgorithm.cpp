#include "RoundVsRoundAlgorithm.hpp"

#include "collision/narrowphase/ContactManifold.hpp"
#include "ContactPatch.hpp"
#include "TubeContact.hpp"

#include <optional>

namespace kp {
ContactManifold RoundVsRoundAlgorithm::collide(const ConvexShape& a, const Transform& poseA, const ConvexShape& b,
                                               const Transform& poseB, const ClosestPoints& closest, Real margin,
                                               Real touching, Real) const {
    // Две круглые формы с перекрывшимися ядрами здесь не разрешаются.
    if (closest.coresOverlap || closest.distance > margin) return {};
    // У двух совпадающих точечных ядер нормаль выбрана при расчёте свидетелей.
    // Торец цилиндра в общем случае даёт площадку, в том числе при глубоком перекрытии.
    const bool points = closest.distance <= -a.radius - b.radius && a.hasPointCore() && b.hasPointCore();
    if (!points) {
        const ContactManifold patch = ContactPatch::between(a, poseA, b, poseB, closest, margin, touching);
        if (patch.count > 0) return patch;
    }
    ContactManifold single;
    single.normal = closest.normal;
    single.add({closest.onA, closest.onB, closest.distance, 0});
    single.roundA = a.rollingRadius(poseA, closest.normal);
    single.roundB = b.rollingRadius(poseB, -1 * closest.normal);
    if (points) return single;

    // Плоского элемента нет: контакт — ближайшие точки. Две трубки, лежащие вдоль друг друга,
    // касаются по отрезку, и к ближайшим точкам добавляются точки на концах их общего участка.
    // Сама точка касания остаётся всегда: у трубок, лежащих крест-накрест, концы общего участка
    // далеко от неё, и без неё у пары не было ни опоры, ни того, чем раздвигать тела, — малый
    // цилиндр на большом проваливался на допуск за каждый отрезок шага.
    const std::optional<Tube> ta = a.tubeTowards(poseA, closest.normal);
    const std::optional<Tube> tb = b.tubeTowards(poseB, -1 * closest.normal);
    return ta && tb ? TubeContact::along(single, *ta, *tb, margin, touching, 1) : single;
}

} // namespace kp
