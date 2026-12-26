#pragma once
// Общее у коротких путей поиска касаний (BoxPatch, FacetPatch, RoundVsHullPatch, RoundVsRoundPatch): когда пара
// уже не нужна и как записать в касание точку.

#include "collision/narrowphase/Contact.hpp"
#include "collision/narrowphase/ContactMargin.hpp"
#include "collision/narrowphase/PlacedPart.hpp"

namespace kp {

// Метка в бите 30 номера черты: опорная грань принадлежит телу B (как в общем поиске, HullClip.hpp).
constexpr std::uint32_t kFaceOnB = 0x40000000u;

// Какие зазоры касанию ещё нужны. Зазор больше maxSeparation, м, не нужен. Не нужен и тот, который пара не закроет
// за кадр (motion; nullptr — движение не в счёт). Для отсеянной пары separationBound получает этот зазор: тела
// разошлись не меньше чем на него, и касания не будет, пока они не сойдутся на столько.
struct Within {
    Real maxSeparation;
    const PairMotion* motion;
    Real& separationBound;
    // Касание нужно и углу, который стоит рядом с краем грани, но не над ней: звено цепи завернёт на грань за кадр.
    bool keepsCorners = false;

    // Зазор gap вдоль единичной нормали n, от A к B: если он лишний, пару можно отсеять.
    bool excludes(Real gap, Vector3 n) const {
        const bool isExcluded = gap > maxSeparation || (motion && gap > motion->needed(n) + kContactDistance);
        if (isExcluded) separationBound = gap;
        return isExcluded;
    }
};

// Часть тела: где она стоит и какое у неё ядро.
struct ShapedPart {
    const PlacedPart& placed;
    const PartCore& core;
};

// Дописывает в касание точку посередине между телами. middle — её место от центра части A: плечи считаются от
// него, а не от начала мира, и вдали от начала точность не падает.
inline void addPoint(Contact& to, const PlacedPart& a, const PlacedPart& b, Vector3 middle, Real gap,
                     std::uint32_t feature) {
    const std::size_t k = to.pointCount++;
    to.points[k] = {toFloat(middle + a.arm), toFloat(middle - (b.centre - a.centre) + b.arm), float(gap), 0};
    to.featureIds[k] = feature;
}

} // namespace kp
