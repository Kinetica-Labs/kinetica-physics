// Поиск пар шага M, как b3UpdateBroadPhasePairs и b3Collide у Box3D. Ход кадра:
// 1. updateShapes — по листу дерева на выпуклую часть тела (прокси), сдвиг листьев за кадр;
// 2. updateCandidates — пары листьев с перекрытыми рамками, ось разделения прошлого кадра переносится (b3SATCache);
// 3. Search::scan — для каждой пары: фильтр и сочленения, перенос площадки прошлого кадра (RecycledContacts),
//    память пустых пар (EmptyPairMemory), память разделённых (SeparationMemory) и только потом точный расчёт касания.
// Параллельно — участками по 64 пары; участки склеиваются по номерам, порядок пар от числа потоков не зависит.

#include "../contact/Recycle.h"
#include "../threads/ColorPass.h"
#include <algorithm>

namespace kp {
namespace {
using boxstep::kSpeculation;
using boxstep::FrameStage;
using boxstep::ColorPass;
using boxstep::SolverTask;
using boxstep::shapeBounds;

// В прокси начало осей совпадает с началом формы. Изменение локального размещения
// поэтому обновляет дерево наравне с движением самого тела.
void setProxy(Body& proxy, const Body& body, int i) {
    const Transform pose=body.partPose(i);
    proxy.position=pose.position;
    proxy.orientation=pose.orientation;
    const auto& shape=body.parts ? (*body.parts)[i].shape : body.shape;
    if (proxy.shape!=shape) proxy.shape=shape; // без атомарного счёта ссылок у неизменной формы
    proxy.mass.inverseMass = body.mass.inverseMass;
}

std::vector<std::pair<int,int>> jointExcludedPairs(const JointSet& joints) {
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
    int fixedShapes=0, lastFixed=0;   // неподвижных частей и номер последней — для CCD по одной опоре
    bool layoutChanged=false, geometryChanged=false;
};

template<class Update>
ShapeChanges updateAllProxies(size_t bodies,size_t shapes,SolverTask* task,const Update& update) {
    ShapeChanges total;
    if (!boxstep::pooled(shapes,boxstep::kParallelBodies)) {
        for (size_t i=0;i<bodies;++i) update(i,total);
        return total;
    }
    std::array<ShapeChanges,32> changes{};
    const size_t grain=(bodies+changes.size()-1)/changes.size();
    const size_t count=(bodies+grain-1)/grain;
    ColorPass{task}.jobs(FrameStage::shapes,count,[&](size_t block) {
        ShapeChanges result;
        for (size_t i=block*grain;i<std::min((block+1)*grain,bodies);++i) update(i,result);
        changes[block]=result;
    });
    for (size_t k=0;k<count;++k) {
        total.layoutChanged|=changes[k].layoutChanged;
        total.geometryChanged|=changes[k].geometryChanged;
        total.fixedShapes+=changes[k].fixedShapes;
        if (changes[k].fixedShapes) total.lastFixed=changes[k].lastFixed;
    }
    return total;
}

// Все части одного первого владельца сортируются вместе. В простом
// случае каждая часть принадлежит отдельному телу и границы уже готовы.
template<class Owners>
StepArray<size_t> ownerAlignedRanges(const std::vector<boxstep::ShapeTree::Pair>& neighbors,const Owners& owners) {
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

// Разделённые пары участка: прежние записи, которые ещё держат, и новые.
struct SeparatedPairs {
    explicit SeparatedPairs(size_t count) { added.reserve(count); kept.reserve(count); }
    StepArray<SeparationMemory::Entry> added;
    StepArray<const SeparationMemory::Entry*> kept;
    size_t cursor = kNoPlace;
};

// Точный расчёт касания пары частей. Ответ — есть ли точки; далёкая пара запоминается разделённой, пока зазор
// не съеден движением (SeparationMemory).
template<class Pairs>
bool collideCandidate(const SeparationMemory::Key& key, const Body& a, const Body& b, Real boundary,
             Real width, BoxAxisCache& axis, const SeparationMemory& separations, SeparatedPairs& separated, Pairs& pairs) {
    const Real limit = width + kContactDistance;
    if (spheresApart(a, b, width)) return false;
    if (const auto* entry = separations.holding(key, a, b, limit, &separated.cursor, separated.added)) {
        separated.kept.push_back(entry);
        return false;
    }
    FarBound bound;
    const auto found = examineIncidentPair(a, b, width, boundary, &bound, width, &axis);
    if (found) {
        auto& pair = pairs.emplace_back(*found);
        pair.a = key[0], pair.b = key[1], pair.partA = key[2], pair.partB = key[3];
        return pair.manifold.count != 0;
    } else if (bound.distance > 0) {
        separated.added.push_back(SeparationMemory::entryOf(key, a, b, bound));
        separated.kept.push_back(&separated.added.back());
    }
    return false;
}
} // namespace

void ShapePairSearch::resize(const std::vector<Body>& bodies) {
    size_t n = 0;
    m_firstProxy.resize(bodies.size()+1);
    for (size_t i=0;i<bodies.size();++i) {
        m_firstProxy[i]=int(n);
        if (bodies[i].shape) n+=size_t(bodies[i].partCount());
    }
    m_firstProxy.back()=int(n);
    m_proxies.resize(n);
    m_extent.resize(n);
    m_recycleExtent.assign(bodies.size(),{});
    m_firstExtent.assign(bodies.size(),std::numeric_limits<Real>::max());
    m_outer.assign(bodies.size(),0);
    m_fast.resize(bodies.size(),0);
    m_layoutChanged = m_proxyOwners.size() != n;
    m_proxyOwners.resize(n);
}

bool ShapePairSearch::parallelSearch() const {
    return boxstep::pooled(m_candidates.size(),boxstep::kParallelPairs) || boxstep::pooled(m_proxies.size(),boxstep::kParallelBodies);
}

bool ShapePairSearch::updateShapes(const std::vector<Body>& bodies,SolverTask* task) {
    resize(bodies);
    m_tree.begin(boxstep::pooled(m_proxies.size(),boxstep::kParallelBodies));
    const auto update=[&](size_t i,ShapeChanges& change) {
        const Body& b = bodies[i];
        if (b.isStatic()) m_fast[i]=0;
        for (int k=m_firstProxy[i];k<m_firstProxy[i+1];++k) {
            const int part=k-m_firstProxy[i];
            const auto owner = std::make_pair(int(i),part);
            change.layoutChanged |= m_proxyOwners[k] != owner;
            m_proxyOwners[k] = owner;
            setProxy(m_proxies[k],b,part);
            const Transform local = b.parts ? (*b.parts)[part].placement : (b.placed ? b.placement : Transform{});
            change.geometryChanged |= m_extent[k].update(m_proxies[k].shape.get(),local);
            if (!m_layoutChanged) m_tree.update(k,m_proxies[k]);
            m_firstExtent[i] = std::min(m_firstExtent[i],m_extent[k].inner);
            m_outer[i] = std::max(m_outer[i],m_extent[k].outer);
            if (b.isStatic() && !isDriven(b)) {
                ++change.fixedShapes;
                change.lastFixed=k;
            } else {
                auto& e = m_recycleExtent[i]; const auto p = m_extent[k].bounds;
                e = {std::max(e.x,p.x),std::max(e.y,p.y),std::max(e.z,p.z)};
            }
        }
    };
    const auto changes=updateAllProxies(bodies.size(),m_proxies.size(),task,update);
    m_fixedCount=changes.fixedShapes;
    m_fixedIndex=changes.lastFixed;
    m_layoutChanged|=changes.layoutChanged;
    if (changes.geometryChanged || m_layoutChanged) { m_tree.reset(m_proxies,m_proxyOwners); m_separations = {}; m_candidates.clear(); return true; }
    return false;
}

void ShapePairSearch::updateCandidates(SolverTask* task) {
    if (m_fixedCount == 1) m_fixedBounds = shapeBounds(m_proxies[m_fixedIndex],0);
    if (!m_tree.findPairs(task)) return;
    const auto& neighbors=m_tree.pairs();
    m_previous.swap(m_candidates);
    m_candidates.resize(neighbors.size());
    const auto fill=[&](size_t begin,size_t end) {
        bool parts=false;
        for (size_t k=begin;k<end;++k) {
            const auto [a,b]=neighbors[k];
            const auto [i,p]=m_proxyOwners[a];
            const auto [j,q]=m_proxyOwners[b];
            parts|=p!=0;
            m_candidates[k]={{i,j,p,q},a,b};
        }
        if (parts) orderByBodies(m_candidates,m_firstProxy.size()-1,begin,end);
        // Как b3SATCache (Box3D contact.c:488–535), переносим только совпадающие ключи.
        size_t cursor=begin ? kNoPlace : 0;
        if (begin) seekEntry(m_previous,m_candidates[begin].key,&cursor,[](const Candidate& c,const EntryKey& key){ return c.key<key; });
        for (size_t i=begin;i<end;++i) {
            auto& pair=m_candidates[i];
            while (cursor<m_previous.size() && m_previous[cursor].key<pair.key) ++cursor;
            if (cursor<m_previous.size() && m_previous[cursor].key==pair.key) pair.axis=m_previous[cursor++].axis;
        }
    };
    if (!boxstep::pooled(neighbors.size(),1024)) return fill(0,neighbors.size());
    const auto plan=ownerAlignedRanges(neighbors,m_proxyOwners);
    ColorPass{task}.jobs(FrameStage::candidates,plan.size()-1,[&](size_t j) { fill(plan[j],plan[j+1]); });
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
        explicit Block(size_t count) : separated(count) { pairs.reserve(count); }
        SeparatedPairs separated;
        StepArray<ContactPair> pairs;
        StepArray<std::pair<size_t,int>> pending; // кандидат и старая поза (-1 для новой)
        size_t slot=0;
        bool newPose=false;
    };

    template<class Pairs> void scan(size_t begin,size_t end,SeparatedPairs& separated,Pairs& pairs,Block& block) const {
        size_t cursor=begin ? kNoPlace : 0;
        EmptyPairMemory::Cursor lookup;
        const auto before=[](const ContactMemory& m,const EntryKey& k) { return m.key<k; };
        const ContactPair blank; // копия не пишет буфер восьми точек при отложенном восстановлении
        for (size_t i=begin;i<end;++i) {
            auto& candidate=geometry.m_candidates[i];
            const auto& key=candidate.key;
            const Body& a=bodies[key[0]]; const Body& b=bodies[key[1]];
            if ((a.isStatic() && b.isStatic()) || !touches(a.filter,b.filter)) continue;
            const auto& blocked=geometry.m_jointExcluded;
            if (std::binary_search(blocked.begin(),blocked.end(),std::make_pair(key[0],key[1]))) continue;
            const bool reusable=!newGeometry && !geometry.m_fast[key[0]] && !geometry.m_fast[key[1]];
            if (cursor==kNoPlace) seekEntry(memory,key,&cursor,before);
            else while (cursor<memory.size() && memory[cursor].key<key) ++cursor;
            if (reusable && cursor<memory.size() && memory[cursor].key==key) {
                auto& pair=pairs.emplace_back(blank);
                const size_t slot=cursor++;
                if (recycled.recover(slot,key,pair,gaps ? &gaps->at(slot) : nullptr)) { pair.reach=kSpeculation; continue; }
                pairs.pop_back();
            }
            if (reusable && empty) {
                const int sample=empty->match(lookup,key,bodies,geometry.m_recycleExtent);
                if (sample>=0) { block.pending.emplace_back(i,sample); continue; }
            }
            const bool touching=collideCandidate(key,geometry.m_proxies[candidate.proxyA],geometry.m_proxies[candidate.proxyB],
                                        boundary,kSpeculation,candidate.axis,geometry.m_separations,separated,pairs);
            if (touching || !empty) continue;
            block.pending.emplace_back(i,-1),block.newPose=true;
        }
    }

    void merge(StepArray<Block>& blocks,std::vector<ContactPair>& pairs) const {
        size_t count=0, kept=0, pending=0;
        bool added=false, newPose=false;
        for (auto& block:blocks) {
            block.slot=count;
            count+=block.pairs.size();
            kept+=block.separated.kept.size();
            added |= !block.separated.added.empty();
            pending+=block.pending.size();
            newPose|=block.newPose;
        }
        pairs.resize(count,ContactPair{});
        const auto publish=[&](size_t i) {
            auto& block=blocks[i];
            std::copy(block.pairs.begin(),block.pairs.end(),pairs.begin()+block.slot);
            block.pairs.clear();
        };
        if (count>=boxstep::kParallelContacts) round.jobs(FrameStage::merge,blocks.size(),publish);
        else for (size_t i=0;i<blocks.size();++i) publish(i);
        if (empty && (newPose || !empty->retainAll(pending))) mergeEmpty(blocks);
        if (!added && kept==geometry.m_separations.size()) return;
        StepArray<const SeparationMemory::Entry*> entries;
        entries.reserve(kept);
        for (const auto& block:blocks) entries.insert(entries.end(),block.separated.kept.begin(),block.separated.kept.end());
        geometry.m_separations.replace(entries);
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
        round.jobs(FrameStage::empty,(all.size()+grain-1)/grain,[&](size_t job) {
            for (size_t at=job*grain;at<std::min(all.size(),(job+1)*grain);++at) {
                const auto& key=geometry.m_candidates[all[at].first].key;
                const int source=all[at].second;
                size_t first=at;
                for (size_t j=at;j-->0;) {
                    const auto& other=geometry.m_candidates[all[j].first].key;
                    if (other[0]!=key[0] || other[1]!=key[1]) break;
                    if (all[j].second==source) first=j;
                }
                empty->put(at,key,first,source,bodies[key[0]],bodies[key[1]]);
            }
        });
    }

    void run(std::vector<ContactPair>& pairs) const {
        const size_t count=geometry.m_candidates.size();
        if (!boxstep::pooled(count,boxstep::kParallelPairs)) {
            geometry.m_tree.rebuild();
            pairs.clear();
            pairs.reserve(memory.size());
            SeparatedPairs separated(count);
            StepArray<Block> single;
            single.emplace_back(0);
            single[0].pending.reserve(count);
            scan(0,count,separated,pairs,single[0]);
            if (empty && (single[0].newPose || !empty->retainAll(single[0].pending.size()))) mergeEmpty(single);
            if (!separated.added.empty() || separated.kept.size()!=geometry.m_separations.size()) geometry.m_separations.replace(separated.kept);
            return;
        }
        constexpr size_t grain=64;
        StepArray<Block> blocks;
        blocks.reserve((count+grain-1)/grain);
        for (size_t i=0;i<count;i+=grain) blocks.emplace_back(std::min(grain,count-i));
        const bool rebuild=geometry.m_tree.stale();
        round.jobs(FrameStage::search,blocks.size()+rebuild,[&](size_t job) {
            if (rebuild && job==0) return geometry.m_tree.rebuild();
            const size_t index=job-rebuild;
            auto& block=blocks[index];
            scan(index*grain,std::min(count,(index+1)*grain),block.separated,block.pairs,block);
        });
        merge(blocks,pairs);
    }
};

void ShapePairSearch::markMotion(int id,const Body& body) {
    for (int i=m_firstProxy[id];i<m_firstProxy[id+1];++i) if (m_proxies[i].shape)
        m_tree.markMotion(i,body.partPose(i-m_firstProxy[id]),m_proxies[i].boundingRadius());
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
    m_jointExcluded = jointExcludedPairs(joints);
    Search search{*this,bodies,memory,boundary,empty,gaps,newGeometry,{memory,bodies,m_recycleExtent},{task}};
    search.run(pairs);
}
} // namespace kp
