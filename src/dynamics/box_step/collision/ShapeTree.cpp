// Box3D be8c73189, dynamic_tree.c и broad_phase.c, MIT.
#include <dynamics/box_step/ShapeTree.h>
#include <collision/ContactPair.h>
#include <collision/broadphase/ReachBounds.h>
#include "../threads/ColorPass.h"

namespace kp::boxstep {
namespace {
constexpr Real reach=kSpeculation+kContactDistance;
// Запас бруска сверх досягаемости, м: b3ComputeShapeMargin и b3UpdateShapeAABBs (shape.c) — у подвижной части
// min(0,05; 0,125 · радиус), у неподвижной — зазор упреждения. Прежний постоянный запас 2 · досягаемость (0,04 м)
// на севшей решётке кубов 0,1 м доставал через соседа: 16 902 пустые пары против 10 533 у Box3D.
Real margin(const Body& proxy) {
    return proxy.isStatic() ? kSpeculation : std::min(Real(0.05),Real(0.125)*proxy.boundingRadius());
}
// Брусок держит часть, пока её точки ушли от позы постройки не дальше запаса (сдвиг плюс дуга поворота).
bool outside(const Transform& pose,const Transform& origin,Real radius,Real slack) {
    const auto turn=pose.orientation*origin.orientation.conjugate();
    const Real drift=(pose.position-origin.position).length()+2*Vector3{turn.x,turn.y,turn.z}.length()*radius;
    return drift>slack;
}
// Пары (меньший, больший номер листа) по возрастанию. Подсчётом по первому номеру — O(пар + листьев),
// внутри корзины пар единицы. std::sort тысячи новых пар летящей кучи стоил 0,067 мс на кадр одним потоком.
void sortPairs(StepArray<ShapeTree::Pair>& pairs,size_t shapes) {
    if (pairs.size()*4<shapes) return std::sort(pairs.begin(),pairs.end());
    StepArray<int> start(shapes+1,0);
    for (const auto& p:pairs) ++start[size_t(p.first)+1];
    for (size_t i=0;i<shapes;++i) start[i+1]+=start[i];
    StepArray<ShapeTree::Pair> sorted(pairs.size());
    StepArray<int> cursor(start.begin(),start.end()-1);
    for (const auto& p:pairs) sorted[size_t(cursor[size_t(p.first)]++)]=p;
    for (size_t i=0;i<shapes;++i) if (start[i+1]-start[i]>1) std::sort(sorted.begin()+start[i],sorted.begin()+start[i+1]);
    pairs.swap(sorted);
}
} // namespace

Bounds shapeBounds(const Body& proxy,Real padding) {
    const auto support=[&](Vector3 local) { return proxy.shape->support(local); };
    return reachBoundsOf(proxy.position,proxy.orientation,proxy.shape->radius,support,0,{},0,padding,0);
}

void ShapeTree::begin(bool parallel) {
    marks_.resize(parallel ? nodes_.size() : 0);
}

// b3DynamicTree_MarkProxyMoved. Лист принадлежит одной части, предки общие.
// Содержимое бруска читается только после возврата всех заданий.
void ShapeTree::mark(int index) {
    if (marks_.empty()) {
        while (index>=0 && !nodes_[index].moved) {
            nodes_[index].moved=true;
            index=nodes_[index].parent;
        }
        return;
    }
    while (index>=0) {
        auto& bit=marks_[index].bit;
        if (bit.load(std::memory_order_relaxed) || bit.fetch_or(1,std::memory_order_relaxed)) break;
        index=nodes_[index].parent;
    }
}

// Предварительная отметка после сдвига. Точную позу проверяем и на входе
// следующего шага, поскольку снаружи разрешены телепортация и смена формы.
void ShapeTree::markMotion(int shape,const Transform& pose,Real radius) {
    const auto& proxy=proxies_[shape];
    if (!marks_.empty() && proxy.leaf>=0 && outside(pose,proxy.origin,radius,proxy.margin)) mark(proxy.leaf);
}

void ShapeTree::update(int shape,const Body& body) {
    auto& proxy=proxies_[shape];
    if (proxy.leaf<0 || !body.shape) return;
    const Transform pose{body.position,body.orientation};
    if (!outside(pose,proxy.origin,body.boundingRadius(),proxy.margin)) return;
    proxy.origin=pose;
    proxy.margin=margin(body);
    nodes_[proxy.leaf].box=shapeBounds(body,reach+proxy.margin);
    mark(proxy.leaf);
}

void ShapeTree::reset(const std::vector<Body>& shapes,const std::vector<Pair>& owners) {
    nodes_.clear();
    proxies_.assign(shapes.size(),{});
    pairs_.clear();
    StepArray<Leaf> leaves;
    leaves.reserve(shapes.size());
    for (size_t i=0;i<shapes.size();++i) {
        const auto& b=shapes[i];
        if (!b.shape) continue;
        proxies_[i].origin={b.position,b.orientation};
        proxies_[i].margin=margin(b);
        const auto box=shapeBounds(b,reach+proxies_[i].margin);
        leaves.push_back({int(nodes_.size()),0.5*(box.lower+box.upper)});
        nodes_.push_back({box,-1,-1,int(i),owners[i].first});
    }
    const bool parallel=!marks_.empty() || pooled(shapes.size(),kParallelBodies);
    buildTree(leaves);
    begin(parallel);
    for (auto& node:nodes_) node.moved=true;
}

// У двух листьев только одна пара соседних поддеревьев с разными путями к ним.
void ShapeTree::collide(int a,int b,StepArray<Pair>& fresh) const {
    const auto& x=nodes_[a];
    const auto& y=nodes_[b];
    if ((!x.moved && !y.moved) || !overlapping(x.box,y.box)) return;
    if (x.shape>=0 && y.shape>=0) {
        if (x.owner!=y.owner) fresh.emplace_back(std::min(x.shape,y.shape),std::max(x.shape,y.shape));
    } else if (x.shape>=0) {
        collide(a,y.left,fresh);
        collide(a,y.left+1,fresh);
    } else if (y.shape>=0) {
        collide(x.left,b,fresh);
        collide(x.left+1,b,fresh);
    } else {
        collide(x.left,y.left,fresh);
        collide(x.left,y.left+1,fresh);
        collide(x.left+1,y.left,fresh);
        collide(x.left+1,y.left+1,fresh);
    }
}

void ShapeTree::selfPairs(StepArray<Pair>& fresh,SolverTask* task) const {
    constexpr size_t grain=64;
    if (marks_.empty() || siblings_.size()<=grain) {
        for (int left:siblings_) collide(left,left+1,fresh);
        return;
    }
    StepArray<StepArray<Pair>> blocks((siblings_.size()+grain-1)/grain);
    ColorPass{task}.jobs(Work::pairs,blocks.size(),[&](size_t block) {
        const size_t end=std::min((block+1)*grain,siblings_.size());
        for (size_t i=block*grain;i<end;++i) collide(siblings_[i],siblings_[i]+1,blocks[block]);
    });
    size_t count=0;
    for (const auto& block:blocks) count+=block.size();
    fresh.reserve(count);
    for (const auto& block:blocks) fresh.insert(fresh.end(),block.begin(),block.end());
}

bool ShapeTree::findPairs(SolverTask* task) {
    if (nodes_.size()<2) return false;
    const bool marked=!marks_.empty() && marks_[0].bit.load(std::memory_order_relaxed);
    if (!nodes_[0].moved && !marked) return false;
    // Родитель предшествует детям. К моменту объединения готовы оба бруска.
    for (size_t i=nodes_.size();i-->0;) {
        auto& node=nodes_[i];
        // После reset помечены и неподвижные листья первого поиска.
        if (marked) node.moved|=marks_[i].bit.load(std::memory_order_relaxed)!=0;
        if (node.moved && node.left>=0) {
            node.box=enclosing(nodes_[node.left].box,nodes_[node.left+1].box);
            siblings_.push_back(node.left);
        }
    }
    StepArray<Pair> fresh;
    selfPairs(fresh,task);
    sortPairs(fresh,proxies_.size());
    kept_.clear();
    size_t matched=0;
    for (auto pair:pairs_) {
        if (!nodes_[proxies_[pair.first].leaf].moved && !nodes_[proxies_[pair.second].leaf].moved)
            kept_.push_back(pair);
        else if (matched<fresh.size() && pair==fresh[matched]) ++matched;
    }
    // При той же длине полное совпадение удалённых ключей с новыми
    // сохраняет места осей SAT. Перестройка брусков всё равно нужна.
    if (matched==fresh.size() && matched+kept_.size()==pairs_.size()) return false;
    pairs_.resize(kept_.size()+fresh.size());
    std::merge(kept_.begin(),kept_.end(),fresh.begin(),fresh.end(),pairs_.begin());
    return true;
}
} // namespace kp::boxstep
