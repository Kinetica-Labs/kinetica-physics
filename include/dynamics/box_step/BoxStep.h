#pragma once
// Импульсы режима сравнения между кадрами. Ключ площадки состоит из номеров тел и частей.
#include <collision/PairFinder.h>
#include <dynamics/time_stepping/SoftStep.h>

namespace kp {
struct BoxAnchorFrame {
    std::array<Vector3,4> a{}, b{};
    std::array<float,4> gap{};
    Vector3 normal, relativePosition;
    Quaternion turnA, turnB;
    const ConvexShape* shapeA = nullptr;
    const ConvexShape* shapeB = nullptr;
    Transform placementA, placementB;
};
struct BoxContactMemory {
    BoxAnchorFrame anchors;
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
    bool started() const { return started_; }
    std::array<int,24> colorSizes() const;
    bool usesWide() const { return wide_; }
    void clear();
private:
    ManifoldMemory manifolds_;
    CandidateMemory candidates_;
    std::vector<BoxContactMemory> last_, next_;
    std::vector<std::vector<Real>> jointImpulses_;
    bool started_ = false;
    bool wide_ = false;
};
} // namespace kp
