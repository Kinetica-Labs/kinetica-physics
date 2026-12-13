#pragma once
#include <collision/SeparationMemory.h>

namespace kp {
// Относительная поза тел в момент последнего свежего поиска их частей.
struct RelativePose {
    Vector3 position;
    Quaternion turnA, turnB;
    static RelativePose of(const Body& a, const Body& b);
    bool fits(const Body& a, const Body& b, Vector3 extentA, Vector3 extentB, Real tolerance) const;
};

// У частей одной пары тел, проверенных в одном кадре, общая опорная поза.
class EmptyPairMemory {
public:
    using Key = SeparationMemory::Key;
    struct Cursor {
        size_t at = kNoPlace;
        int sample = -1;
        bool valid = false;
    };
    void begin();
    int match(Cursor& cursor, const Key& key, const std::vector<Body>& bodies, const std::vector<Vector3>& extents) const;
    bool retainAll(size_t matches);
    // Запись найденных пустых пар потоками: сначала число записей, затем каждая на своё место at.
    // Поза — общая у частей одной пары тел; её номер — место первой из них (first), так что
    // нумерация не зависит от того, какой поток пишет. old — старая поза пары или -1 (поза сейчас).
    void place(size_t count, int recovered);
    void put(size_t at, const Key& key, size_t first, int old, const Body& a, const Body& b);
    bool recover(const Key& key, const std::vector<Body>& bodies, const std::vector<Vector3>& extents);
    void remember(const Key& key, const Body& a, const Body& b);
    int recovered() const { return m_recovered; }
private:
    struct Sample {
        RelativePose pose;
        int next = -2; // -2 до проверки, -1 у неподходящей позы
    };
    struct Entry { Key key; int sample; };
    std::vector<Entry> m_old, m_current;
    std::vector<Sample> m_oldPoses, m_poses;
    size_t m_cursor=0;
    int m_bodyA = -1, m_bodyB = -1, m_freshPose = -1, m_recovered = 0;
    int add(const RelativePose& pose);
};
} // namespace kp
