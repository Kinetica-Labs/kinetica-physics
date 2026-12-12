#include <dynamics/box_step/BoxStep.h>
#include "FloatEnvironment.h"
#include <algorithm>
#include <stdexcept>

namespace kp {
void BoxContactGaps::begin(const std::vector<Body>& bodies, size_t slots) {
    current_.resize(slots);
    observed_ = slots == 0;
    if (observed_) return;
    if (!readers_) readers_ = std::make_shared<std::mutex>();
    const auto fp=boxstep::FloatControl::read();
    control_={fp.control,fp.flags};
    poses_.resize(bodies.size());
    for (size_t i=0; i<bodies.size(); ++i) poses_[i]={bodies[i].position,bodies[i].orientation};
}

void BoxContactGaps::observe(const std::vector<BoxContactMemory>& cache, std::vector<ContactPair>& pairs) const {
    if (!readers_) return;
    const std::lock_guard<std::mutex> lock(*readers_);
    if (observed_) return;
    const boxstep::ScopedFloatControl original({control_[0],control_[1]});
    size_t slot=0;
    for (auto& pair : pairs) {
        if (pair.recycledIndex<0 || pair.manifold.count) continue;
        const PairFinder::Key key{pair.a,pair.b,pair.partA,pair.partB};
        while (slot<cache.size() && cache[slot].key<key) ++slot;
        if (slot==cache.size() || cache[slot].key!=key) throw std::logic_error("missing recycled manifold");
        const auto& c=cache[slot];
        const auto& e=c.anchors;
        const auto& a=poses_[pair.a]; const auto& b=poses_[pair.b];
        const auto qa=a.orientation*e.reference.turnA.conjugate(), qb=b.orientation*e.reference.turnB.conjugate();
        for (int i=0; i<c.count; ++i) {
            const Vector3 half=(0.5*e.gap[i])*e.normal;
            pair.manifold.add({a.position+qa.rotate(e.a[i])-half,b.position+qb.rotate(e.b[i])+half,
                               at(size_t(pair.recycledIndex))[i],c.features[i]});
        }
    }
    observed_=true;
}
} // namespace kp
