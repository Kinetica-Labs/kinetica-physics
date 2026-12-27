#include "DrivenSupports.hpp"

#include "ConeMath.hpp"
#include "body/PoseIntegration.hpp"
#include "math/FloatLanes.hpp"

#include <algorithm>
#include <limits>

namespace kp {

int DrivenSupports::add(int index, const Body& body) {
    if (!isDriven(body)) return -1;
    const auto known = std::find(m_bodies.begin(), m_bodies.end(), index);
    if (known != m_bodies.end()) return int(known - m_bodies.begin());

    m_bodies.push_back(index);
    BodyState& copy = m_states.emplace_back();
    copy.linearVelocity = toFloat(body.linearVelocity());
    copy.angularVelocity = toFloat(body.angularVelocity());
    copy.deltaRotation.scalarPart = 1;
    return int(m_states.size()) - 1;
}

void DrivenSupports::advance(Real h) {
    for (BodyState& state : m_states) integratePose(state, float(h), std::numeric_limits<float>::infinity());
}

// Скорость точки — v + ω × r, ускорение — ω × (ω × r); обе в осях точек, у тела A со знаком минус.
void DrivenSupports::movePoints(const PatchSupports& supports, const Lanes& live, const Lanes3& armA,
                                const Lanes3& armB, ConePatch& patch) const {
    patch.drivenVelocity = patch.centripetal = Lanes3{};
    const auto add = [&](int support, const Lanes3& arm, const Lanes& sign, const Lanes& pinned) {
        if (support < 0) return;
        const BodyState& body = m_states[support];
        const Lanes3 angularVelocity = wide(packed(toReal(body.angularVelocity)));
        const Lanes3 spinVelocity = cross(angularVelocity, arm);
        const Lanes3 linearVelocity = wide(packed(toReal(body.linearVelocity)));
        patch.drivenVelocity = patch.drivenVelocity + sign * toAxes(patch, linearVelocity + spinVelocity);
        patch.centripetal = patch.centripetal + sign * pinned * toAxes(patch, cross(angularVelocity, spinVelocity));
    };
    add(supports.a, armA, -live, patch.pinnedA);
    add(supports.b, armB, live, patch.pinnedB);
}

} // namespace kp
