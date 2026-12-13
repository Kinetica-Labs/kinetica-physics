#include "../contact/Recycle.h"
#include "../threads/ColorPass.h"
#include <algorithm>

namespace kp {
namespace {
using boxstep::kSpeculation;
using boxstep::Work;
using boxstep::ColorPass;
using boxstep::SolverTask;
using boxstep::shapeBounds;

// В прокси начало осей совпадает с началом формы. Изменение локального размещения
// поэтому обновляет дерево наравне с движением самого тела.
void setShape(Body& proxy, const Body& body, int i) {
    const Transform pose=body.partPose(i);
    proxy.position=pose.position;
    proxy.orientation=pose.orientation;
    proxy.shape=body.parts ? (*body.parts)[i].shape : body.shape;
    proxy.mass.inverseMass = body.mass.inverseMass;
}

std::vector<std::pair<int,int>> excluded(const JointSet& joints) {
    std::vector<std::pair<int,int>> result;
    for (const Joint& joint : joints)
        if (!joint.collides()) result.emplace_back(std::min(joint.a,joint.b), std::max(joint.a,joint.b));
    std::sort(result.begin(), result.end());
    return result;
}

// ShapeTree возвращает (тело A, часть A, тело B, часть B).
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
ShapeChanges updateParts(size_t bodies,size_t shapes,SolverTask* task,const Update& update) {
    ShapeChanges total;
    if (!boxstep::pooled(shapes,boxstep::kParallelBodies)) {
        for (size_t i=0;i<bodies;++i) update(i,total);
        return total;
    }
    std::array<ShapeChanges,32> changes{};
    const size_t grain=(bodies+changes.size()-1)/changes.size();
    const size_t count=(bodies+grain-1)/grain;
    ColorPass{task}.jobs(Work::shapes,count,[&](size_t block) {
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

// Все части одного первого владельца сортируются вместе. В простом
// случае каждая часть принадлежит отдельному телу и границы уже готовы.
template<class Owners>
StepArray<size_t> groups(const std::vector<boxstep::ShapeTree::Pair>& neighbors,const Owners& owners) {
    const size_t grain=std::max(size_t(128),neighbors.size()/32);
    StepArray<size_t> result{0};
    size_t end=grain;
    while (end<neighbors.size()) {
        const int owner=owners[neighbors[end-1].first].first;
        while (end<neighbors.size() && owner==owners[neighbors[end].first].first) ++end;
        if (end<neighbors.size()) result.push_back(end);
        end+=grain;
    }
    result.push_back(neighbors.size());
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

void ShapePairSearch::resize(const std::vector<Body>& bodies) {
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

bool ShapePairSearch::parallelSearch() const {
    return boxstep::pooled(candidates_.size(),boxstep::kParallelPairs) || boxstep::pooled(shapes_.size(),boxstep::kParallelBodies);
}

bool ShapePairSearch::updateShapes(const std::vector<Body>& bodies,SolverTask* task) {
    resize(bodies);
    tree_.begin(boxstep::pooled(shapes_.size(),boxstep::kParallelBodies));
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
            if (!layoutChanged_) tree_.update(k,shapes_[k]);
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
    const auto changes=updateParts(bodies.size(),shapes_.size(),task,update);
    fixedCount_=changes.fixed;
    fixedIndex_=changes.last;
    layoutChanged_|=changes.layout;
    if (changes.geometry || layoutChanged_) { tree_.reset(shapes_,owners_); apart_ = {}; candidates_.clear(); return true; }
    return false;
}

void ShapePairSearch::updateCandidates(SolverTask* task) {
    if (fixedCount_ == 1) fixedBounds_ = shapeBounds(shapes_[fixedIndex_],0);
    if (!tree_.findPairs(task)) return;
    const auto& neighbors=tree_.pairs();
    previous_.swap(candidates_);
    candidates_.resize(neighbors.size());
    const auto fill=[&](size_t begin,size_t end) {
        bool parts=false;
        for (size_t k=begin;k<end;++k) {
            const auto [a,b]=neighbors[k];
            const auto [i,p]=owners_[a];
            const auto [j,q]=owners_[b];
            parts|=p!=0;
            candidates_[k]={{i,j,p,q},a,b};
        }
        if (parts) orderByBodies(candidates_,first_.size()-1,begin,end);
        // Как b3SATCache (Box3D contact.c:488–535), переносим только совпадающие ключи.
        size_t cursor=begin ? kNoPlace : 0;
        if (begin) seekEntry(previous_,candidates_[begin].key,&cursor,[](const Candidate& c,const EntryKey& key){ return c.key<key; });
        for (size_t i=begin;i<end;++i) {
            auto& pair=candidates_[i];
            while (cursor<previous_.size() && previous_[cursor].key<pair.key) ++cursor;
            if (cursor<previous_.size() && previous_[cursor].key==pair.key) pair.axis=previous_[cursor++].axis;
        }
    };
    if (!boxstep::pooled(neighbors.size(),1024)) return fill(0,neighbors.size());
    const auto plan=groups(neighbors,owners_);
    ColorPass{task}.jobs(Work::candidates,plan.size()-1,[&](size_t j) { fill(plan[j],plan[j+1]); });
}

// Сравнения на одном участке читают старую память. Каждая ось и каждый
// зазор принадлежат одному ключу. Новые записи присоединяются по номеру участка.
struct ShapePairSearch::Search {
    ShapePairSearch& geometry;
    const std::vector<Body>& bodies;
    const std::vector<ContactMemory>& memory;
    Real boundary;
    EmptyPairMemory* empty;
    RecycledContactGaps* gaps;
    bool newGeometry;
    boxstep::RecycledContacts recycled;
    ColorPass round;

    struct Block {
        explicit Block(size_t count) : far(count) { pairs.reserve(count); }
        Distant far;
        StepArray<ContactPair> pairs;
        StepArray<std::pair<size_t,int>> pending; // кандидат и старая поза (-1 для новой)
        size_t slot=0;
        bool newPose=false;
    };

    template<class Pairs> void scan(size_t begin,size_t end,Distant& far,Pairs& pairs,Block* block) const {
        size_t cursor=begin ? kNoPlace : 0;
        EmptyPairMemory::Cursor lookup;
        const auto before=[](const ContactMemory& m,const EntryKey& k) { return m.key<k; };
        const ContactPair blank; // копия не пишет буфер восьми точек при отложенном восстановлении
        for (size_t i=begin;i<end;++i) {
            auto& candidate=geometry.candidates_[i];
            const auto& key=candidate.key;
            const Body& a=bodies[key[0]]; const Body& b=bodies[key[1]];
            if ((a.isStatic() && b.isStatic()) || !touches(a.filter,b.filter)) continue;
            const auto& blocked=geometry.blocked_;
            if (std::binary_search(blocked.begin(),blocked.end(),std::make_pair(key[0],key[1]))) continue;
            const bool reusable=!newGeometry && !geometry.fast_[key[0]] && !geometry.fast_[key[1]];
            if (cursor==kNoPlace) seekEntry(memory,key,&cursor,before);
            else while (cursor<memory.size() && memory[cursor].key<key) ++cursor;
            if (reusable && cursor<memory.size() && memory[cursor].key==key) {
                auto& pair=pairs.emplace_back(blank);
                const size_t slot=cursor++;
                if (recycled.recover(slot,key,pair,gaps ? &gaps->at(slot) : nullptr)) { pair.reach=kSpeculation; continue; }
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
        if (count>=boxstep::kParallelContacts) round.jobs(Work::merge,blocks.size(),publish);
        else for (size_t i=0;i<blocks.size();++i) publish(i);
        if (empty && (newPose || !empty->retainAll(pending))) mergeEmpty(blocks);
        if (!fresh && kept==geometry.apart_.size()) return;
        StepArray<const SeparationMemory::Entry*> entries;
        entries.reserve(kept);
        for (const auto& block:blocks) entries.insert(entries.end(),block.far.kept.begin(),block.far.kept.end());
        geometry.apart_.replace(entries);
    }

    // Пустые пары всех участков подряд, в порядке ключей. Части одной пары тел идут подряд, и поза
    // у них общая, если общий источник: старая поза (тот же номер) или поиск в этом кадре (-1).
    // Каждая запись ищет первую такую назад по своей паре тел и пишет своё место параллельно.
    void mergeEmpty(const StepArray<Block>& blocks) const {
        StepArray<std::pair<size_t,int>> all;
        int recovered=0;
        for (const auto& block:blocks) {
            all.insert(all.end(),block.pending.begin(),block.pending.end());
            for (const auto& item:block.pending) recovered+=item.second>=0;
        }
        empty->place(all.size(),recovered);
        constexpr size_t grain=256;
        round.jobs(Work::empty,(all.size()+grain-1)/grain,[&](size_t job) {
            for (size_t at=job*grain;at<std::min(all.size(),(job+1)*grain);++at) {
                const auto& key=geometry.candidates_[all[at].first].key;
                const int source=all[at].second;
                size_t first=at;
                for (size_t j=at;j-->0;) {
                    const auto& other=geometry.candidates_[all[j].first].key;
                    if (other[0]!=key[0] || other[1]!=key[1]) break;
                    if (all[j].second==source) first=j;
                }
                empty->put(at,key,first,source,bodies[key[0]],bodies[key[1]]);
            }
        });
    }

    void run(std::vector<ContactPair>& pairs) const {
        const size_t count=geometry.candidates_.size();
        if (!boxstep::pooled(count,boxstep::kParallelPairs)) {
            geometry.tree_.rebuild();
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
        const bool rebuild=geometry.tree_.stale();
        round.jobs(Work::search,blocks.size()+rebuild,[&](size_t job) {
            if (rebuild && job==0) return geometry.tree_.rebuild();
            const size_t index=job-rebuild;
            auto& block=blocks[index];
            scan(index*grain,std::min(count,(index+1)*grain),block.far,block.pairs,&block);
        });
        merge(blocks,pairs);
    }
};

void ShapePairSearch::markMotion(int id,const Body& body) {
    for (int i=first_[id];i<first_[id+1];++i) if (shapes_[i].shape)
        tree_.markMotion(i,body.partPose(i-first_[id]),shapes_[i].boundingRadius());
}

void ShapePairSearch::collect(const std::vector<Body>& bodies, const JointSet& joints,
                           const std::vector<ContactMemory>& memory, Real boundary, std::vector<ContactPair>& pairs,
                           EmptyPairMemory* empty, RecycledContactGaps* gaps,SolverTask* task) {
    const bool newGeometry = updateShapes(bodies,task);
    if (empty) {
        if (newGeometry) *empty = {};
        empty->begin();
    }
    updateCandidates(task);
    blocked_ = excluded(joints);
    Search search{*this,bodies,memory,boundary,empty,gaps,newGeometry,{memory,bodies,recycleExtent_},{task}};
    search.run(pairs);
}
} // namespace kp
