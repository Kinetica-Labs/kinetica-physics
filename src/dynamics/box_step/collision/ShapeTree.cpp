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
    m_marks.resize(parallel ? m_nodes.size() : 0);
}

// b3DynamicTree_MarkProxyMoved. Лист принадлежит одной части, предки общие.
// Содержимое бруска читается только после возврата всех заданий.
void ShapeTree::mark(int index) {
    if (m_marks.empty()) {
        while (index>=0 && !m_nodes[index].moved) {
            m_nodes[index].moved=true;
            index=m_nodes[index].parent;
        }
        return;
    }
    while (index>=0) {
        auto& bit=m_marks[index].bit;
        if (bit.load(std::memory_order_relaxed) || bit.fetch_or(1,std::memory_order_relaxed)) break;
        index=m_nodes[index].parent;
    }
}

// Предварительная отметка после сдвига. Точную позу проверяем и на входе
// следующего шага, поскольку снаружи разрешены телепортация и смена формы.
void ShapeTree::markMotion(int shape,const Transform& pose,Real radius) {
    const auto& proxy=m_proxies[shape];
    if (!m_marks.empty() && proxy.leaf>=0 && outside(pose,proxy.origin,radius,proxy.margin)) mark(proxy.leaf);
}

void ShapeTree::update(int shape,const Body& body) {
    auto& proxy=m_proxies[shape];
    if (proxy.leaf<0 || !body.shape) return;
    const Transform pose{body.position,body.orientation};
    if (!outside(pose,proxy.origin,body.boundingRadius(),proxy.margin)) return;
    proxy.origin=pose;
    proxy.margin=margin(body);
    m_nodes[proxy.leaf].box=shapeBounds(body,reach+proxy.margin);
    mark(proxy.leaf);
}

void ShapeTree::reset(const std::vector<Body>& shapes,const std::vector<Pair>& owners) {
    m_nodes.clear();
    m_proxies.assign(shapes.size(),{});
    m_pairs.clear();
    StepArray<Leaf> leaves;
    leaves.reserve(shapes.size());
    for (size_t i=0;i<shapes.size();++i) {
        const Body& proxy=shapes[i];
        if (!proxy.shape) continue;
        m_proxies[i].origin={proxy.position,proxy.orientation};
        m_proxies[i].margin=margin(proxy);
        const auto box=shapeBounds(proxy,reach+m_proxies[i].margin);
        leaves.push_back({int(m_nodes.size()),0.5*(box.lower+box.upper)});
        m_nodes.push_back({box,-1,-1,int(i),owners[i].first});
    }
    const bool parallel=!m_marks.empty() || pooled(shapes.size(),kParallelBodies);
    buildTree(leaves);
    begin(parallel);
    for (auto& node:m_nodes) node.moved=true;
}

// У двух листьев только одна пара соседних поддеревьев с разными путями к ним.
void ShapeTree::collide(int a,int b,StepArray<Pair>& newPairs) const {
    const Node& nodeA=m_nodes[a];
    const Node& nodeB=m_nodes[b];
    if ((!nodeA.moved && !nodeB.moved) || !overlapping(nodeA.box,nodeB.box)) return;
    if (nodeA.shape>=0 && nodeB.shape>=0) {
        if (nodeA.owner!=nodeB.owner) newPairs.emplace_back(std::min(nodeA.shape,nodeB.shape),std::max(nodeA.shape,nodeB.shape));
    } else if (nodeA.shape>=0) {
        collide(a,nodeB.left,newPairs);
        collide(a,nodeB.left+1,newPairs);
    } else if (nodeB.shape>=0) {
        collide(nodeA.left,b,newPairs);
        collide(nodeA.left+1,b,newPairs);
    } else {
        collide(nodeA.left,nodeB.left,newPairs);
        collide(nodeA.left,nodeB.left+1,newPairs);
        collide(nodeA.left+1,nodeB.left,newPairs);
        collide(nodeA.left+1,nodeB.left+1,newPairs);
    }
}

void ShapeTree::selfPairs(StepArray<Pair>& newPairs,SolverTask* task) const {
    constexpr size_t grain=64;
    if (m_marks.empty() || m_siblings.size()<=grain) {
        for (int left:m_siblings) collide(left,left+1,newPairs);
        return;
    }
    StepArray<StepArray<Pair>> blocks((m_siblings.size()+grain-1)/grain);
    ColorPass{task}.jobs(FrameStage::pairs,blocks.size(),[&](size_t block) {
        const size_t end=std::min((block+1)*grain,m_siblings.size());
        for (size_t i=block*grain;i<end;++i) collide(m_siblings[i],m_siblings[i]+1,blocks[block]);
    });
    size_t count=0;
    for (const auto& block:blocks) count+=block.size();
    newPairs.reserve(count);
    for (const auto& block:blocks) newPairs.insert(newPairs.end(),block.begin(),block.end());
}

bool ShapeTree::findPairs(SolverTask* task) {
    if (m_nodes.size()<2) return false;
    const bool marked=!m_marks.empty() && m_marks[0].bit.load(std::memory_order_relaxed);
    if (!m_nodes[0].moved && !marked) return false;
    // Родитель предшествует детям. К моменту объединения готовы оба бруска.
    for (size_t i=m_nodes.size();i-->0;) {
        auto& node=m_nodes[i];
        // После reset помечены и неподвижные листья первого поиска.
        if (marked) node.moved|=m_marks[i].bit.load(std::memory_order_relaxed)!=0;
        if (node.moved && node.left>=0) {
            node.box=enclosing(m_nodes[node.left].box,m_nodes[node.left+1].box);
            m_siblings.push_back(node.left);
        }
    }
    StepArray<Pair> newPairs;
    selfPairs(newPairs,task);
    sortPairs(newPairs,m_proxies.size());
    m_kept.clear();
    size_t matched=0;
    for (auto pair:m_pairs) {
        if (!m_nodes[m_proxies[pair.first].leaf].moved && !m_nodes[m_proxies[pair.second].leaf].moved)
            m_kept.push_back(pair);
        else if (matched<newPairs.size() && pair==newPairs[matched]) ++matched;
    }
    // При той же длине полное совпадение удалённых ключей с новыми
    // сохраняет места осей SAT. Перестройка брусков всё равно нужна.
    if (matched==newPairs.size() && matched+m_kept.size()==m_pairs.size()) return false;
    m_pairs.resize(m_kept.size()+newPairs.size());
    std::merge(m_kept.begin(),m_kept.end(),newPairs.begin(),newPairs.end(),m_pairs.begin());
    return true;
}
} // namespace kp::boxstep
