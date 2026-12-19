#pragma once
// Импульсы режима сравнения между кадрами. Ключ площадки состоит из номеров тел и частей.
#include <collision/PairFinder.h>
#include <dynamics/time_stepping/SoftStep.h>
#include <dynamics/box_step/ShapePairs.h>
#include <dynamics/box_step/EmptyMemory.h>
#include <dynamics/box_step/ContactSchedule.h>
#include <dynamics/box_step/ContactGaps.h>

namespace kp {
namespace boxstep { template<class T> struct State; }
struct ManifoldAnchors {
    std::array<Vector3,4> a{}, b{};
    std::array<float,4> gap{};
    Vector3 normal;
    RelativePose reference;
    const ConvexShape* shapeA = nullptr;
    const ConvexShape* shapeB = nullptr;
    Real radiusA = 0, radiusB = 0;
    Transform placementA, placementB;
    bool pinnedA = false, pinnedB = false; // точка касания держится за материал тела, а не катится по нему
    float width = 0; // толщина более тонкой детали пары вдоль нормали, м; 0 — касание всегда мягкое (firmWidth)
};
struct ContactMemory {
    ManifoldAnchors anchors;
    PairFinder::Key key{};
    std::array<std::uint32_t, 4> features{};
    std::array<float, 4> normal{};
    Vector3 tangent, rolling;
    float twist = 0;
    int count = 0, color = -1;
    unsigned char bodyRoles = 0;
};

class BoxStep {
public:
    void run(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt,
             const SoftStep& settings, std::vector<ContactPair>& pairs, const StageObserver& observer);
    bool started() const { return m_started; }
    int wideContacts() const { return m_wideContacts; }
    bool reusedSchedule() const { return m_schedule.reused; }
    int recycledEmpty() const { return m_empty.recovered(); }
    int solvedContacts() const { return int(m_last.size()); }
    int solvedPoints() const {
        int rows = 0;
        for (const auto& patch : m_last) rows += patch.count;
        return rows;
    }
    void clear();
    // Тело посреди кадра для приборов (StepObserver): скорости решателя, сдвиг и поворот от позы начала кадра.
    struct LiveBody { Vector3 v, w, shift; Quaternion turn; };
    bool live(size_t body, LiveBody& out) const; // false — вне кадра
private:
    friend class World;
    friend class StepObserver;
    void observe(std::vector<ContactPair>& pairs) const { m_gaps.observe(m_last,pairs); }
    void runFrame(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt,
                  const SoftStep& settings, std::vector<ContactPair>& pairs, const StageObserver& observer);
    ShapePairSearch m_geometry;
    EmptyPairMemory m_empty;
    boxstep::ContactSchedule m_schedule;
    RecycledContactGaps m_gaps;
    std::vector<ContactMemory> m_last, m_next;
    std::vector<std::vector<Real>> m_jointImpulses;
    bool m_started = false;
    int m_wideContacts = 0;
    const boxstep::State<float>* m_live = nullptr;
    size_t m_liveCount = 0;
};
} // namespace kp
