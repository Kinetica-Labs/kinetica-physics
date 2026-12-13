#pragma once
#include <dynamics/box_step/BoxStep.h>

namespace kp::boxstep {
class RecycledContacts {
public:
    RecycledContacts(const std::vector<ContactMemory>& cache, const std::vector<Body>& bodies, const std::vector<Vector3>& extents)
        : cache_(cache), bodies_(bodies), extents_(extents) {}
    bool recover(size_t index, const PairFinder::Key& key, ContactPair& out, std::array<Real,4>* gaps) const;
    static bool sameShapes(const ManifoldAnchors& entry, const Body& a, const Body& b, const PairFinder::Key& key);
    static void remember(ManifoldAnchors& entry,const Body& a,const Body& b,const ContactPair& pair);
private:
    const std::vector<ContactMemory>& cache_;
    const std::vector<Body>& bodies_;
    const std::vector<Vector3>& extents_;
};
} // namespace kp::boxstep
