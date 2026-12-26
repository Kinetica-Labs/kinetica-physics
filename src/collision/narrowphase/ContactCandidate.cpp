#include "collision/narrowphase/ContactManifold.hpp"

namespace kp {

ContactCandidates orderedCandidates(const ContactCandidates& points, Real touching) {
    ContactCandidates out;
    out.resize(points.size());
    orderCandidates(points.data(), int(points.size()), touching, out.data());
    return out;
}

} // namespace kp
