#pragma once
#include <dynamics/box_step/ShapeTree.h>
#include <collision/narrowphase/BoxAxes.h>
#include <collision/SeparationMemory.h>
#include <joints/JointSet.h>

namespace kp {
struct ContactMemory;
class EmptyPairMemory;
class RecycledContactGaps;

// Подвижные препятствия пути быстрого тела: сдвиг каждого тела за кадр, м, и пары тел (меньший, больший номер) по возрастанию,
// у которых уже есть касание, — их ведёт решатель. Без них путь проверяется только по неподвижным, как у Box3D.
struct MovingObstacles {
    const Vector3* moves = nullptr;
    const std::pair<int,int>* touching = nullptr;
    size_t touchingCount = 0;
};

// Дискретный поиск с одним листом дерева на выпуклую часть. Все номера в ответе
// по-прежнему относятся к исходным телам и их частям.
class ShapePairSearch {
public:
    void collect(const std::vector<Body>& bodies, const JointSet& joints,
                 const std::vector<ContactMemory>& memory, Real boundary, std::vector<ContactPair>& pairs,
                 EmptyPairMemory* empty = nullptr, RecycledContactGaps* gaps = nullptr, boxstep::SolverTask* task = nullptr);
    bool parallelSearch() const;
    void markMotion(int id,const Body& body);
    Real sweepFraction(int id, const std::vector<Body>& bodies, Vector3 translation, Quaternion turn, const MovingObstacles& moving = {}) const;
    Real finishMotion(int id, const std::vector<Body>& bodies, Vector3 translation, Quaternion turn,
                      Vector3 velocity, Vector3 omega, Real dt, const MovingObstacles& moving = {});
private:
    struct Search;
    struct Extent {
        const ConvexShape* shape = nullptr;
        Transform local;
        Real radius = 0, halfLength = 0, coreRadius = 0, inner = 0, outer = 0;
        Vector3 bounds;
        bool update(const ConvexShape* next, const Transform& placement);
    };
    std::vector<Extent> m_extent;
    std::vector<Vector3> m_recycleExtent;
    std::vector<Real> m_firstExtent, m_outer;
    std::vector<unsigned char> m_fast;
    std::vector<int> m_firstProxy;
    std::vector<std::pair<int,int>> m_jointExcluded;
    struct Candidate {
        SeparationMemory::Key key;
        int proxyA, proxyB;
        BoxAxisCache axis{};  // ось разделения прошлого кадра, как b3SATCache
    };
    void resize(const std::vector<Body>& bodies);
    bool updateShapes(const std::vector<Body>& bodies,boxstep::SolverTask* task);
    void updateCandidates(boxstep::SolverTask* task);
    std::vector<Candidate> m_candidates, m_previous;
    bool m_layoutChanged = true;
    // Если неподвижная часть одна, для CCD достаточно проверить её напрямую.
    int m_fixedCount = 0, m_fixedIndex = 0;
    Bounds m_fixedBounds{};
    boxstep::ShapeTree m_tree;
    SeparationMemory m_separations;
    std::vector<Body> m_proxies;
    std::vector<std::pair<int,int>> m_proxyOwners;
};
} // namespace kp
