#pragma once
// Общее у коротких путей поиска (BoxPatch, RoundPatch): какая пара ещё нужна и запись точки касания.

#include <collision/ContactPair.h>
#include <dynamics/box_step/Contact.h>
#include <dynamics/box_step/PlacedPart.h>

namespace kp::boxstep {

// Пара не нужна, если зазор вдоль n — единичной, от A к B, — больше margin, м, или движение за кадр её не сведёт. Тогда far — этот зазор:
// тела разошлись не меньше чем на него — или столько пройдут, пока касания не станет.
struct Within {
    Real margin;
    const PairMotion* motion;
    Real& far;
    bool excludes(Real gap, Vector3 n) const { return (gap > margin || (motion && gap > motion->needed(n) + kContactDistance)) && (far = gap, true); }
};

// Точка касания — посередине между телами. middle — её место от центра A: плечи до обоих центров масс считаются от него, и вдали от
// начала мира точность прежняя.
inline void addPoint(Contact& to, const PlacedPart& a, const PlacedPart& b, Vector3 middle, Real gap, std::uint32_t feature)
{
    const std::size_t k = to.count++;
    to.points[k] = {narrow(middle + a.arm), narrow(middle - (b.centre - a.centre) + b.arm), float(gap), 0};
    to.features[k] = feature;
}

} // namespace kp::boxstep
