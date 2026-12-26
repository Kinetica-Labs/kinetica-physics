#include "collision/narrowphase/ContactManifold.hpp"

namespace kp {

ContactCandidates orderedCandidates(const ContactCandidates& points) {
    ContactCandidates out;
    out.resize(points.size());
    orderCandidates(points.data(), int(points.size()), out.data());
    return out;
}

} // namespace kp
