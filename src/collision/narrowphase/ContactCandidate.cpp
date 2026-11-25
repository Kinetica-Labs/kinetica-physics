#include <collision/narrowphase/ContactCandidate.h>

namespace kp {

ContactCandidates ContactCandidate::ordered(const ContactCandidates& points, Real touching) {
    ContactCandidates out;
    out.resize(points.size());
    orderCandidates(points.data(), int(points.size()), touching, out.data());
    return out;
}

} // namespace kp
