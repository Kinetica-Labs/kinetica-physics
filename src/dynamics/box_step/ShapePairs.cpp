#include "Recycle.h"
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

Bounds expanded(const Body& proxy, Real slack) {
    const auto support = [&](Vector3 local) { return proxy.shape->support(local); };
    return reachBoundsOf(proxy.position, proxy.orientation, proxy.shape->radius, support, 0, {}, 0,
                         kSpeculation + kContactDistance, slack);
}

std::vector<std::pair<int,int>> excluded(const JointSet& joints) {
    std::vector<std::pair<int,int>> result;
    for (const Joint& joint : joints)
        if (!joint.collides()) result.emplace_back(std::min(joint.a,joint.b), std::max(joint.a,joint.b));
    std::sort(result.begin(), result.end());
    return result;
}

struct Distant {
    explicit Distant(size_t count) { fresh.reserve(count); kept.reserve(count); }
    StepArray<SeparationMemory::Entry> fresh;
    StepArray<const SeparationMemory::Entry*> kept;
    size_t cursor = kNoPlace;
};

bool examine(const SeparationMemory::Key& key, const Body& a, const Body& b, Real boundary,
             SeparationMemory& apart, Distant& far, std::vector<ContactPair>& pairs) {
    constexpr Real limit = kSpeculation + kContactDistance;
    if (spheresApart(a, b, kSpeculation)) return false;
    if (const auto* entry = apart.holding(key, a, b, limit, &far.cursor, far.fresh)) {
        far.kept.push_back(entry);
        return false;
    }
    FarBound bound;
    const auto found = examineIncidentPair(a, b, kSpeculation, boundary, &bound, kSpeculation);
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

bool BoxShapePairs::updateShapes(const std::vector<Body>& bodies) {
    size_t n = 0;
    for (const auto& b : bodies) if (b.shape) n += size_t(b.partCount());
    shapes_.resize(n);
    extent_.resize(n);
    first_.resize(bodies.size()+1);
    recycleExtent_.assign(bodies.size(),{});
    firstExtent_.assign(bodies.size(),std::numeric_limits<Real>::max());
    outer_.assign(bodies.size(),0);
    fast_.resize(bodies.size(),0);
    layoutChanged_ = owners_.size() != n;
    owners_.resize(n);
    bool geometryChanged = false;
    size_t k = 0;
    for (size_t i=0; i<bodies.size(); ++i) {
        const Body& b = bodies[i];
        if (b.isStatic()) fast_[i]=0;
        first_[i] = int(k);
        if (!b.shape) continue;
        for (int part=0; part<b.partCount(); ++part,++k) {
            const auto owner = std::make_pair(int(i),part);
            layoutChanged_ |= owners_[k] != owner;
            owners_[k] = owner;
            setShape(shapes_[k],b,part);
            const Transform local = b.parts ? (*b.parts)[part].placement : (b.placed ? b.placement : Transform{});
            geometryChanged |= extent_[k].update(shapes_[k].shape.get(),local);
            firstExtent_[i] = std::min(firstExtent_[i],extent_[k].inner);
            outer_[i] = std::max(outer_[i],extent_[k].outer);
            if (!b.isStatic() || isDriven(b)) {
                auto& e = recycleExtent_[i]; const auto p = extent_[k].bounds;
                e = {std::max(e.x,p.x),std::max(e.y,p.y),std::max(e.z,p.z)};
            }
        }
    }
    first_.back() = int(owners_.size());
    if (geometryChanged || layoutChanged_) { tree_ = {}; apart_ = {}; return true; }
    return false;
}

void BoxShapePairs::updateCandidates() {
    const StepArray<Real> reach(shapes_.size(), kSpeculation + kContactDistance);
    const auto bounds = [&](int i, Real slack) { return expanded(shapes_[i],slack); };
    bool changed = false;
    const auto& neighbors = tree_.update(shapes_,reach,bounds,&changed);
    if (!changed && !layoutChanged_) return;
    candidates_.clear();
    candidates_.reserve(neighbors.size());
    for (const auto& [a,b] : neighbors) {
        const auto [i,p] = owners_[a];
        const auto [j,q] = owners_[b];
        if (i != j) candidates_.push_back({{i,j,p,q},a,b});
    }
    std::sort(candidates_.begin(),candidates_.end(),[](const auto& a,const auto& b){ return a.key < b.key; });
}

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
    const boxstep::RecycledContacts recycled(memory,bodies,recycleExtent_);
    Distant far(candidates_.size());
    size_t cursor = 0;
    pairs.clear();
    pairs.reserve(memory.size());
    for (const auto& candidate : candidates_) {
        const auto& key = candidate.key;
        const Body& a = bodies[key[0]]; const Body& b = bodies[key[1]];
        if ((a.isStatic() && b.isStatic()) || !touches(a.filter,b.filter)) continue;
        if (std::binary_search(blocked_.begin(),blocked_.end(),std::make_pair(key[0],key[1]))) continue;
        while (cursor < memory.size() && memory[cursor].key < key) ++cursor;
        const bool reusable = !newGeometry && !fast_[key[0]] && !fast_[key[1]];
        if (reusable && cursor < memory.size() && memory[cursor].key == key) {
            auto& pair = pairs.emplace_back();
            if (recycled.recover(cursor, key, pair,gaps ? &gaps->at(cursor) : nullptr)) { pair.reach = kSpeculation; continue; }
            pairs.pop_back();
        }
        if (reusable && empty && empty->recover(key,bodies,recycleExtent_)) continue;
        const bool touching = examine(key,shapes_[candidate.a],shapes_[candidate.b],boundary,apart_,far,pairs);
        if (!touching && empty) empty->remember(key,a,b);
    }
    // Каждого ключа кандидата в списке ровно один. Если сохранились все старые
    // границы и не вычислено новых, содержимое памяти уже соответствует кадру.
    if (!far.fresh.empty() || far.kept.size()!=apart_.size()) apart_.replace(far.kept);
}
} // namespace kp
