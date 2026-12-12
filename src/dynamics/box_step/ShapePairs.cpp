#include "Recycle.h"
#include "Parallel.h"
#include <collision/broadphase/ReachBounds.h>
#include <algorithm>

namespace kp {
namespace {
constexpr Real kSpeculation = 0.02; // м, базовая полоса Box3D.

// В прокси начало осей совпадает с началом формы. Изменение локального размещения
// поэтому обновляет дерево наравне с движением самого тела.
void setShape(Body& proxy, const Body& body, int i) {
    const auto& shape = body.parts ? (*body.parts)[i].shape : body.shape;
    const Transform pose = body.parts ? Transform{body.position,body.orientation} : body.pose();
    if (body.parts) {
        const Transform& local = (*body.parts)[i].placement;
        proxy.position = pose.point(local.position);
        proxy.orientation = pose.orientation * local.orientation;
    } else {
        proxy.position = pose.position;
        proxy.orientation = pose.orientation;
    }
    proxy.shape = shape;
    proxy.mass.inverseMass = body.mass.inverseMass;
}

Bounds shapeBounds(const Body& proxy, Real padding) {
    const auto support = [&](Vector3 local) { return proxy.shape->support(local); };
    return reachBoundsOf(proxy.position, proxy.orientation, proxy.shape->radius, support, 0, {}, 0,
                         padding, 0);
}

std::vector<std::pair<int,int>> excluded(const JointSet& joints) {
    std::vector<std::pair<int,int>> result;
    for (const Joint& joint : joints)
        if (!joint.collides()) result.emplace_back(std::min(joint.a,joint.b), std::max(joint.a,joint.b));
    std::sort(result.begin(), result.end());
    return result;
}

// CandidateMemory возвращает (тело A, часть A, тело B, часть B).
// Два устойчивых прохода по B и A сохраняют порядок частей внутри пары тел.
template<class Pair>
void orderByBodies(std::vector<Pair>& pairs, size_t bodies, size_t begin, size_t end) {
    const auto earlier = [](const Pair& a, const Pair& b) { return a.key < b.key; };
    if (std::is_sorted(pairs.begin()+begin,pairs.begin()+end,earlier)) return;
    StepArray<size_t> next(bodies);
    StepArray<Pair> bySecond(end-begin);
    const auto distribute = [&](const Pair* source, Pair* dest, int column) {
        std::fill(next.begin(),next.end(),0);
        for (size_t i=0;i<end-begin;++i) ++next[source[i].key[column]];
        size_t first = 0;
        for (auto& bucket : next) {
            const auto count = bucket;
            bucket = first;
            first += count;
        }
        for (size_t i=0;i<end-begin;++i) dest[next[source[i].key[column]]++] = source[i];
    };
    distribute(pairs.data()+begin,bySecond.data(),1);
    distribute(bySecond.data(),pairs.data()+begin,0);
}

struct ShapeChanges {
    int fixed=0, last=0;
    bool layout=false, geometry=false;
};

template<class Update>
ShapeChanges updateParts(size_t bodies,size_t shapes,const Update& update) {
    ShapeChanges total;
    if (!boxstep::pooled(shapes,boxstep::kParallelBodies)) {
        for (size_t i=0;i<bodies;++i) update(i,total);
        return total;
    }
    std::array<ShapeChanges,32> changes{};
    const size_t grain=(bodies+changes.size()-1)/changes.size();
    const size_t count=(bodies+grain-1)/grain;
    boxstep::dispatch(count,[&](size_t block) {
        ShapeChanges result;
        for (size_t i=block*grain;i<std::min((block+1)*grain,bodies);++i) update(i,result);
        changes[block]=result;
    });
    for (size_t k=0;k<count;++k) {
        total.layout|=changes[k].layout;
        total.geometry|=changes[k].geometry;
        total.fixed+=changes[k].fixed;
        if (changes[k].fixed) total.last=changes[k].last;
    }
    return total;
}

// Полные группы с одинаковым первым владельцем нельзя разрезать:
// пары разных частей сортируются вместе. Считаем места до заполнения.
struct Group {
    size_t begin, slot;
};
template<class Owners>
StepArray<Group> groups(const std::vector<CandidateMemory::Pair>& neighbors,const Owners& owners) {
    const size_t grain=std::max(size_t(128),neighbors.size()/32);
    StepArray<Group> result{{0,0}};
    int last=-1;
    size_t slot=0;
    for (size_t k=0;k<neighbors.size();++k) {
        const auto [a,b]=neighbors[k];
        const int i=owners[a].first;
        if (i!=last && k-result.back().begin>=grain) result.push_back({k,slot});
        last=i;
        slot+=i!=owners[b].first;
    }
    result.push_back({neighbors.size(),slot});
    return result;
}

struct Distant {
    explicit Distant(size_t count) { fresh.reserve(count); kept.reserve(count); }
    StepArray<SeparationMemory::Entry> fresh;
    StepArray<const SeparationMemory::Entry*> kept;
    size_t cursor = kNoPlace;
};

template<class Pairs>
bool examine(const SeparationMemory::Key& key, const Body& a, const Body& b, Real boundary,
             Real width, BoxAxisCache& axis, const SeparationMemory& apart, Distant& far, Pairs& pairs) {
    const Real limit = width + kContactDistance;
    if (spheresApart(a, b, width)) return false;
    if (const auto* entry = apart.holding(key, a, b, limit, &far.cursor, far.fresh)) {
        far.kept.push_back(entry);
        return false;
    }
    FarBound bound;
    const auto found = examineIncidentPair(a, b, width, boundary, &bound, width, &axis);
    if (found) {
        auto& pair = pairs.emplace_back(*found);
        pair.a = key[0], pair.b = key[1], pair.partA = key[2], pair.partB = key[3];
        return pair.manifold.count != 0;
    } else if (bound.distance > 0) {
        far.fresh.push_back(SeparationMemory::entryOf(key, a, b, bound));
        far.kept.push_back(&far.fresh.back());
    }
    return false;
}
} // namespace

void BoxShapePairs::resize(const std::vector<Body>& bodies) {
    size_t n = 0;
    first_.resize(bodies.size()+1);
    for (size_t i=0;i<bodies.size();++i) {
        first_[i]=int(n);
        if (bodies[i].shape) n+=size_t(bodies[i].partCount());
    }
    first_.back()=int(n);
    shapes_.resize(n);
    extent_.resize(n);
    recycleExtent_.assign(bodies.size(),{});
    firstExtent_.assign(bodies.size(),std::numeric_limits<Real>::max());
    outer_.assign(bodies.size(),0);
    fast_.resize(bodies.size(),0);
    layoutChanged_ = owners_.size() != n;
    owners_.resize(n);
}

bool BoxShapePairs::updateShapes(const std::vector<Body>& bodies) {
    resize(bodies);
    const auto update=[&](size_t i,ShapeChanges& change) {
        const Body& b = bodies[i];
        if (b.isStatic()) fast_[i]=0;
        for (int k=first_[i];k<first_[i+1];++k) {
            const int part=k-first_[i];
            const auto owner = std::make_pair(int(i),part);
            change.layout |= owners_[k] != owner;
            owners_[k] = owner;
            setShape(shapes_[k],b,part);
            const Transform local = b.parts ? (*b.parts)[part].placement : (b.placed ? b.placement : Transform{});
            change.geometry |= extent_[k].update(shapes_[k].shape.get(),local);
            firstExtent_[i] = std::min(firstExtent_[i],extent_[k].inner);
            outer_[i] = std::max(outer_[i],extent_[k].outer);
            if (b.isStatic() && !isDriven(b)) {
                ++change.fixed;
                change.last=k;
            } else {
                auto& e = recycleExtent_[i]; const auto p = extent_[k].bounds;
                e = {std::max(e.x,p.x),std::max(e.y,p.y),std::max(e.z,p.z)};
            }
        }
    };
    const auto changes=updateParts(bodies.size(),shapes_.size(),update);
    fixedCount_=changes.fixed;
    fixedIndex_=changes.last;
    layoutChanged_|=changes.layout;
    if (changes.geometry || layoutChanged_) { tree_ = {}; apart_ = {}; candidates_.clear(); return true; }
    return false;
}

void BoxShapePairs::updateCandidates() {
    if (fixedCount_ == 1) fixedBounds_ = shapeBounds(shapes_[fixedIndex_],0);
    const StepArray<Real> reach(shapes_.size(), kSpeculation + kContactDistance);
    const auto bounds = [&](int i, Real slack) { return shapeBounds(shapes_[i],kSpeculation + kContactDistance + slack); };
    bool changed = false;
    CandidateMemory::QueryJobs jobs=nullptr;
    if (boxstep::pooled(shapes_.size(),boxstep::kParallelBodies)) jobs=boxstep::dispatch;
    const auto& neighbors = tree_.update(shapes_,reach,bounds,&changed,jobs);
    if (!changed && !layoutChanged_) return;
    previous_.swap(candidates_);
    const auto fill=[&](Group from,Group to,auto append) {
        size_t slot=from.slot;
        for (size_t k=from.begin;k<to.begin;++k) {
            const auto [a,b]=neighbors[k];
            const auto [i,p]=owners_[a];
            const auto [j,q]=owners_[b];
            if (i!=j) append(slot++,Candidate{{i,j,p,q},a,b});
        }
        orderByBodies(candidates_,first_.size()-1,from.slot,slot);
        // Как b3SATCache (Box3D contact.c:488–535), переносим только совпадающие ключи.
        size_t cursor=kNoPlace;
        const auto before=[](const Candidate& c,const EntryKey& key){ return c.key<key; };
        for (size_t i=from.slot;i<slot;++i) {
            auto& pair=candidates_[i];
            seekEntry(previous_,pair.key,&cursor,before);
            if (cursor<previous_.size() && previous_[cursor].key==pair.key) pair.axis=previous_[cursor].axis;
        }
    };
    if (!boxstep::pooled(neighbors.size(),1024)) {
        candidates_.clear();
        candidates_.reserve(neighbors.size());
        fill({0,0},{neighbors.size(),0},[&](size_t,const Candidate& c){ candidates_.push_back(c); });
        return;
    }
    const auto plan=groups(neighbors,owners_);
    candidates_.resize(plan.back().slot);
    boxstep::dispatch(plan.size()-1,[&](size_t j) {
        fill(plan[j],plan[j+1],[&](size_t k,const Candidate& c){ candidates_[k]=c; });
    });
}

// Сравнения на одном участке читают старую память. Каждая ось и каждый
// зазор принадлежат одному ключу. Новые записи присоединяются по номеру участка.
struct BoxShapePairs::Search {
    BoxShapePairs& geometry;
    const std::vector<Body>& bodies;
    const std::vector<BoxContactMemory>& memory;
    Real boundary;
    BoxEmptyMemory* empty;
    BoxContactGaps* gaps;
    bool newGeometry;
    boxstep::RecycledContacts recycled;

    struct Block {
        explicit Block(size_t count) : far(count) { pairs.reserve(count); }
        Distant far;
        StepArray<ContactPair> pairs;
        StepArray<std::pair<size_t,int>> pending; // кандидат и старая поза (-1 для новой)
        size_t slot=0;
        bool newPose=false;
    };

    template<class Pairs> void scan(size_t begin,size_t end,Distant& far,Pairs& pairs,Block* block) const {
        size_t cursor=kNoPlace;
        BoxEmptyMemory::Cursor lookup;
        const auto before=[](const BoxContactMemory& m,const EntryKey& k) { return m.key<k; };
        const ContactPair blank; // копия не пишет буфер восьми точек при отложенном восстановлении
        for (size_t i=begin;i<end;++i) {
            auto& candidate=geometry.candidates_[i];
            const auto& key=candidate.key;
            const Body& a=bodies[key[0]]; const Body& b=bodies[key[1]];
            if ((a.isStatic() && b.isStatic()) || !touches(a.filter,b.filter)) continue;
            const auto& blocked=geometry.blocked_;
            if (std::binary_search(blocked.begin(),blocked.end(),std::make_pair(key[0],key[1]))) continue;
            const bool reusable=!newGeometry && !geometry.fast_[key[0]] && !geometry.fast_[key[1]];
            if (reusable && seekEntry(memory,key,&cursor,before)<memory.size() && memory[cursor].key==key) {
                auto& pair=pairs.emplace_back(blank);
                if (recycled.recover(cursor,key,pair,gaps ? &gaps->at(cursor) : nullptr)) { pair.reach=kSpeculation; continue; }
                pairs.pop_back();
            }
            if (reusable && empty) {
                if (!block && empty->recover(key,bodies,geometry.recycleExtent_)) continue;
                if (block) {
                    const int sample=empty->match(lookup,key,bodies,geometry.recycleExtent_);
                    if (sample>=0) { block->pending.emplace_back(i,sample); continue; }
                }
            }
            const bool touching=examine(key,geometry.shapes_[candidate.a],geometry.shapes_[candidate.b],
                                        boundary,kSpeculation,candidate.axis,geometry.apart_,far,pairs);
            if (touching || !empty) continue;
            if (block) block->pending.emplace_back(i,-1),block->newPose=true;
            else empty->remember(key,a,b);
        }
    }

    void merge(StepArray<Block>& blocks,std::vector<ContactPair>& pairs) const {
        size_t count=0, kept=0, pending=0;
        bool fresh=false, newPose=false;
        for (auto& block:blocks) {
            block.slot=count;
            count+=block.pairs.size();
            kept+=block.far.kept.size();
            fresh |= !block.far.fresh.empty();
            pending+=block.pending.size();
            newPose|=block.newPose;
        }
        pairs.resize(count,ContactPair{});
        const auto publish=[&](size_t i) {
            auto& block=blocks[i];
            std::copy(block.pairs.begin(),block.pairs.end(),pairs.begin()+block.slot);
            block.pairs.clear();
        };
        if (count>=boxstep::kParallelContacts) boxstep::dispatch(blocks.size(),publish);
        else for (size_t i=0;i<blocks.size();++i) publish(i);
        if (empty && (newPose || !empty->retainAll(pending))) mergeEmpty(blocks);
        if (!fresh && kept==geometry.apart_.size()) return;
        StepArray<const SeparationMemory::Entry*> entries;
        entries.reserve(kept);
        for (const auto& block:blocks) entries.insert(entries.end(),block.far.kept.begin(),block.far.kept.end());
        geometry.apart_.replace(entries);
    }

    void mergeEmpty(const StepArray<Block>& blocks) const {
        for (const auto& block:blocks) {
            for (const auto& [i,sample]:block.pending) {
                const auto& key=geometry.candidates_[i].key;
                if (sample>=0) empty->keep(key,sample);
                else empty->remember(key,bodies[key[0]],bodies[key[1]]);
            }
        }
    }

    void run(std::vector<ContactPair>& pairs) const {
        const size_t count=geometry.candidates_.size();
        if (!boxstep::pooled(count,boxstep::kParallelPairs)) {
            pairs.clear();
            pairs.reserve(memory.size());
            Distant far(count);
            scan(0,count,far,pairs,nullptr);
            if (!far.fresh.empty() || far.kept.size()!=geometry.apart_.size()) geometry.apart_.replace(far.kept);
            return;
        }
        constexpr size_t grain=64;
        StepArray<Block> blocks;
        blocks.reserve((count+grain-1)/grain);
        for (size_t i=0;i<count;i+=grain) blocks.emplace_back(std::min(grain,count-i));
        boxstep::dispatch(blocks.size(),[&](size_t index) {
            auto& block=blocks[index];
            scan(index*grain,std::min(count,(index+1)*grain),block.far,block.pairs,&block);
        });
        merge(blocks,pairs);
    }
};

void BoxShapePairs::collect(const std::vector<Body>& bodies, const JointSet& joints,
                           const std::vector<BoxContactMemory>& memory, Real boundary, std::vector<ContactPair>& pairs,
                           BoxEmptyMemory* empty, BoxContactGaps* gaps) {
    const bool newGeometry = updateShapes(bodies);
    if (empty) {
        if (newGeometry) *empty = {};
        empty->begin();
    }
    updateCandidates();
    blocked_ = excluded(joints);
    Search search{*this,bodies,memory,boundary,empty,gaps,newGeometry,{memory,bodies,recycleExtent_}};
    search.run(pairs);
}
} // namespace kp
