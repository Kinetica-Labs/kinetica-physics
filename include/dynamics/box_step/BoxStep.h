#pragma once
// Импульсы режима сравнения между кадрами. Ключ площадки состоит из номеров тел и частей.
#include <collision/PairFinder.h>
#include <dynamics/time_stepping/SoftStep.h>

namespace kp {
struct BoxContactMemory {
    PairFinder::Key key{};
    std::array<std::uint32_t, 4> features{};
    std::array<float, 4> normal{};
    Vector3 tangent, rolling;
    float twist = 0;
    int count = 0, color = -1;
};

class BoxStep {
public:
    void run(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt,
             const SoftStep& settings, std::vector<ContactPair>& pairs, const StageObserver& observer);
    void clear();
private:
    ManifoldMemory manifolds_;
    CandidateMemory candidates_;
    std::vector<BoxContactMemory> last_;
    std::vector<std::vector<Real>> jointImpulses_;
    float previousH_ = 0;
};
} // namespace kp
