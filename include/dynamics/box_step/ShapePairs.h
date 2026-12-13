#pragma once
#include <dynamics/box_step/ShapeTree.h>
#include <collision/narrowphase/BoxAxes.h>
#include <collision/SeparationMemory.h>
#include <joints/JointSet.h>

namespace kp {
struct ContactMemory;
class EmptyPairMemory;
class RecycledContactGaps;

// Дискретный поиск с одним листом дерева на выпуклую часть. Все номера в ответе
// по-прежнему относятся к исходным телам и их частям.
class ShapePairSearch {
public:
    void collect(const std::vector<Body>& bodies, const JointSet& joints,
                 const std::vector<ContactMemory>& memory, Real boundary, std::vector<ContactPair>& pairs,
                 EmptyPairMemory* empty = nullptr, RecycledContactGaps* gaps = nullptr, boxstep::SolverTask* task = nullptr);
    bool parallelSearch() const;
    void markMotion(int id,const Body& body);
    Real sweepFraction(int id, const std::vector<Body>& bodies, Vector3 translation, Quaternion turn) const;
    Real finishMotion(int id, const std::vector<Body>& bodies, Vector3 translation, Quaternion turn,
                      Vector3 velocity, Vector3 omega, Real dt);
private:
    struct Search;
    struct Extent {
        const ConvexShape* shape = nullptr;
        Transform local;
        Real radius = 0, halfLength = 0, coreRadius = 0, inner = 0, outer = 0;
        Vector3 bounds;
        bool update(const ConvexShape* next, const Transform& placement);
    };
    std::vector<Extent> extent_;
    std::vector<Vector3> recycleExtent_;
    std::vector<Real> firstExtent_, outer_;
    std::vector<unsigned char> fast_;
    std::vector<int> first_;
    std::vector<std::pair<int,int>> blocked_;
    struct Candidate {
        SeparationMemory::Key key;
        int a, b;
        BoxAxisCache axis{};
    };
    void resize(const std::vector<Body>& bodies);
    bool updateShapes(const std::vector<Body>& bodies,boxstep::SolverTask* task);
    void updateCandidates(boxstep::SolverTask* task);
    std::vector<Candidate> candidates_, previous_;
    bool layoutChanged_ = true;
    // Если неподвижная часть одна, для CCD достаточно проверить её напрямую.
    int fixedCount_ = 0, fixedIndex_ = 0;
    Bounds fixedBounds_{};
    boxstep::ShapeTree tree_;
    SeparationMemory apart_;
    std::vector<Body> shapes_;
    std::vector<std::pair<int,int>> owners_;
};
} // namespace kp
