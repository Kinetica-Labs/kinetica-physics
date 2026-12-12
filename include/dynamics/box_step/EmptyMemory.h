#pragma once
#include <collision/SeparationMemory.h>

namespace kp {
// Относительная поза тел в момент последнего свежего поиска их частей.
struct BoxRelativePose {
    Vector3 position;
    Quaternion turnA, turnB;
    static BoxRelativePose of(const Body& a, const Body& b);
    bool fits(const Body& a, const Body& b, Vector3 extentA, Vector3 extentB, Real tolerance) const;
};

// У частей одной пары тел, проверенных в одном кадре, общая опорная поза.
class BoxEmptyMemory {
public:
    using Key = SeparationMemory::Key;
    void begin();
    bool recover(const Key& key, const std::vector<Body>& bodies, const std::vector<Vector3>& extents);
    void remember(const Key& key, const Body& a, const Body& b);
    int recovered() const { return recovered_; }
private:
    struct Sample {
        BoxRelativePose pose;
        int next = -2; // -2 ещё не проверена в этом кадре, -1 срок истёк.
    };
    struct Entry { Key key; int sample; };
    std::vector<Entry> old_, current_;
    std::vector<Sample> oldPoses_, poses_;
    size_t cursor_ = 0;
    int bodyA_ = -1, bodyB_ = -1, freshPose_ = -1, recovered_ = 0;
    int add(const BoxRelativePose& pose);
};
} // namespace kp
