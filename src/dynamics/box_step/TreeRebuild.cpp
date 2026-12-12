// b3DynamicTree_Rebuild и b3PartitionMid, Box3D be8c73189, MIT.
#include <dynamics/box_step/ShapeTree.h>
#include <algorithm>

namespace kp::boxstep {
// Целая неподвижная ветвь становится одним листом построения.
// При большой высоте один раз раскрываем и такие ветви.
void ShapeTree::gather(int index,StepArray<Leaf>& leaves) const {
    const auto& node=nodes_[index];
    if (node.left>=0 && (node.moved || height_>kMaxDepth)) {
        gather(node.left,leaves);
        gather(node.left+1,leaves);
    } else {
        leaves.push_back({index,0.5*(node.box.lower+node.box.upper)});
    }
}

int ShapeTree::partitionMid(Leaf* leaves,int count,int depth) {
    if (count<=2 || depth>=16) return count/2;
    Bounds span{leaves[0].center,leaves[0].center};
    for (int i=1;i<count;++i) span=enclosing(span,{leaves[i].center,leaves[i].center});
    const Vector3 d=span.upper-span.lower;
    const auto axis=d.x>=d.y && d.x>=d.z ? &Vector3::x : d.y>=d.z ? &Vector3::y : &Vector3::z;
    const Real pivot=0.5*(span.lower.*axis+span.upper.*axis);
    int i=0,j=count;
    while (i<j) {
        while (i<j && leaves[i].center.*axis<pivot) ++i;
        while (i<j && leaves[j-1].center.*axis>=pivot) --j;
        if (i<j) std::swap(leaves[i++],leaves[--j]);
    }
    return i>0 && i<count ? i : count/2;
}

void ShapeTree::copyBranch(int from,int to,int parent,int depth) {
    auto& node=spare_[to];
    node=nodes_[from];
    node.moved=false;
    node.parent=parent;
    if (node.shape>=0) {
        proxies_[node.shape].leaf=to;
        height_=std::max(height_,depth);
        return;
    }
    const int left=node.left;
    node.left=int(spare_.size());
    spare_.resize(spare_.size()+2);
    copyBranch(left,node.left,to,depth+1);
    copyBranch(left+1,node.left+1,to,depth+1);
}

void ShapeTree::build(Leaf* leaves,int count,int to,int parent,int depth) {
    if (count==1) return copyBranch(leaves->node,to,parent,depth);
    const int split=partitionMid(leaves,count,depth);
    const int left=int(spare_.size());
    spare_.resize(spare_.size()+2);
    build(leaves,split,left,to,depth+1);
    build(leaves+split,count-split,left+1,to,depth+1);
    spare_[to]={enclosing(spare_[left].box,spare_[left+1].box),parent,left};
}

void ShapeTree::buildTree(StepArray<Leaf>& leaves) {
    height_=0;
    spare_.clear();
    if (!leaves.empty()) {
        spare_.reserve(2*proxies_.size()-1);
        spare_.resize(1);
        build(leaves.data(),int(leaves.size()),0,-1,0);
    }
    nodes_.swap(spare_);
    marks_.clear();
    siblings_.clear();
}

void ShapeTree::rebuild() {
    if (!stale()) return;
    StepArray<Leaf> leaves;
    leaves.reserve(siblings_.size()+1);
    gather(0,leaves);
    const bool parallel=!marks_.empty();
    buildTree(leaves);
    begin(parallel);
}
} // namespace kp::boxstep
