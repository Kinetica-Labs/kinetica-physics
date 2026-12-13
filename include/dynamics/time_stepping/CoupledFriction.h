#pragma once
#include <dynamics/time_stepping/DirectJoints.h>
#include <dynamics/time_stepping/SoftContact.h>
#include <array>

namespace kp {
class CoupledFriction {
public:
    CoupledFriction(SoftContact& first, SoftContact& second) : m_pair{&first, &second} {}
    static bool participates(const SoftContact& contact);
    bool solve(StepArray<SolverBody>& states, const DirectJoints& guides, Real h, Real rollingArm);

private:
    std::array<Bond, 4> tangentRows() const;
    std::array<SoftContact*, 2> m_pair;
};
}
