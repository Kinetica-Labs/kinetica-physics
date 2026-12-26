#include "joints/JointSet.hpp"

#include <algorithm>

namespace kp {

JointSet::JointSet(const JointSet& other) {
    for (const Slot& slot : other.m_joints) m_joints.push_back({slot.copy(*slot.joint), slot.copy});
}

Real JointSet::largestError(const std::vector<Body>& bodies) const {
    Real largest = 0;
    for (const Joint& joint : *this)
        for (const Bond& bond : joint.bonds(bodies, bodies))
            largest = std::max(largest, bond.oneSided ? -bond.gap : abs(bond.error));
    return largest;
}

} // namespace kp
