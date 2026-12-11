#pragma once
#include "ContactData.h"

namespace kp::boxstep {
class RecycledContacts final : public PairFinder::Recycling {
public:
    RecycledContacts(const std::vector<BoxContactMemory>& cache, const std::vector<Body>& bodies);
    bool recover(const PairFinder::Key& key,const Body& a,const Body& b,ContactPair& out) const override;
    static void remember(BoxAnchorFrame& entry,const Body& a,const Body& b,const ContactPair& pair);
private:
    const std::vector<BoxContactMemory>& cache_;
    StepArray<Vector3> extents_;
};
} // namespace kp::boxstep
