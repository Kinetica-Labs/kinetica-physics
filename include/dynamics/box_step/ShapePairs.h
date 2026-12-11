#pragma once
#include <collision/CandidateMemory.h>
#include <collision/SeparationMemory.h>
#include <joints/JointSet.h>

namespace kp {
struct BoxContactMemory;

// Дискретный поиск с одним листом дерева на выпуклую часть. Все номера в ответе
// по-прежнему относятся к исходным телам и их частям.
class BoxShapePairs {
public:
    void collect(const std::vector<Body>& bodies, const JointSet& joints,
                 const std::vector<BoxContactMemory>& memory, Real boundary, std::vector<ContactPair>& pairs);
    Real sweepFraction(int id, const std::vector<Body>& bodies, Vector3 translation, Quaternion turn) const;
private:
    void recordExtent(size_t proxy, const ConvexShape* shape, Real previousRadius);
    std::vector<Real> inner_, firstExtent_, outer_;
    std::vector<int> first_;
    std::vector<std::pair<int,int>> blocked_;
    struct Candidate {
        SeparationMemory::Key key;
        int a, b;
    };
    void updateShapes(const std::vector<Body>& bodies);
    StepArray<Candidate> candidates(const std::vector<Body>& bodies, const JointSet& joints);
    CandidateMemory tree_;
    SeparationMemory apart_;
    std::vector<Body> shapes_;
    std::vector<Real> radii_;
    std::vector<std::pair<int,int>> owners_;
};
} // namespace kp
