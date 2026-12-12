#pragma once
// Перестраиваемая часть дерева Box3D (MIT, THIRD_PARTY_NOTICES.md).
// Лист — выпуклая часть. До следующего поиска CCD читает прежние бруски.
#include <body/Body.h>
#include <collision/broadphase/Bounds.h>
#include <math/StepMemory.h>
#include <atomic>
#include <utility>

namespace kp::boxstep {
constexpr Real kSpeculation=0.02; // м
Bounds shapeBounds(const Body& proxy,Real padding);

class SolverTask;
class ShapeTree {
public:
    using Pair=std::pair<int,int>;
    void begin(bool parallel);
    void markMotion(int shape,const Transform& pose,Real radius);
    void update(int shape,const Body& proxy);
    void reset(const std::vector<Body>& shapes,const std::vector<Pair>& owners);
    bool findPairs(SolverTask* task);
    const std::vector<Pair>& pairs() const { return pairs_; }
    const Bounds& box(int shape) const { return nodes_[size_t(proxies_[size_t(shape)].leaf)].box; } // раздутый брусок листа
    bool stale() const { return !siblings_.empty(); }
    void rebuild();

    template<class Visit> void query(const Bounds& bounds,Visit&& visit) const {
        if (nodes_.empty()) return;
        int stack[2*kMaxDepth+2],count=1;
        stack[0]=0;
        while (count) {
            const auto& node=nodes_[stack[--count]];
            if (!overlapping(node.box,bounds)) continue;
            if (node.shape>=0) visit(node.shape);
            else stack[count++]=node.left,stack[count++]=node.left+1;
        }
    }

private:
    static constexpr int kMaxDepth=48;
    struct Proxy { Transform origin; Real margin=0; int leaf=-1; };
    struct Node {
        Bounds box;
        int parent=-1,left=-1,shape=-1,owner=-1;
        bool moved=false;
    };
    struct Mark {
        std::atomic<unsigned> bit{0};
        Mark()=default;
        Mark(const Mark& other) : bit(other.bit.load(std::memory_order_relaxed)) {}
        Mark& operator=(const Mark& other) {
            bit.store(other.bit.load(std::memory_order_relaxed),std::memory_order_relaxed);
            return *this;
        }
    };
    struct Leaf { int node; Vector3 center; };
    void mark(int index);
    void collide(int a,int b,StepArray<Pair>& fresh) const;
    void selfPairs(StepArray<Pair>& fresh,SolverTask* task) const;
    void gather(int index,StepArray<Leaf>& leaves) const;
    static int partitionMid(Leaf* leaves,int count,int depth);
    void copyBranch(int from,int to,int parent,int depth);
    void build(Leaf* leaves,int count,int to,int parent,int depth);
    void buildTree(StepArray<Leaf>& leaves);

    std::vector<Node> nodes_, spare_;
    std::vector<Proxy> proxies_;
    std::vector<Mark> marks_; // только при параллельной записи предков
    std::vector<int> siblings_;
    std::vector<Pair> pairs_, kept_;
    int height_=0;
};
} // namespace kp::boxstep
