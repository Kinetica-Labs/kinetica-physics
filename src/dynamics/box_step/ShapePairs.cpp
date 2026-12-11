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

void examine(const SeparationMemory::Key& key, const Body& a, const Body& b, Real boundary,
             SeparationMemory& apart, Distant& far, std::vector<ContactPair>& pairs) {
    constexpr Real limit = kSpeculation + kContactDistance;
    if (spheresApart(a, b, kSpeculation)) return;
    if (const auto* entry = apart.holding(key, a, b, limit, &far.cursor, far.fresh)) {
        far.kept.push_back(entry);
        return;
    }
    FarBound bound;
    const auto found = examinePairWithin(a, b, kSpeculation, boundary, &bound, kSpeculation);
    if (found) {
        auto& pair = pairs.emplace_back(*found);
        pair.a = key[0], pair.b = key[1], pair.partA = key[2], pair.partB = key[3];
    } else if (bound.distance > 0) {
        far.fresh.push_back(SeparationMemory::entryOf(key, a, b, bound));
        far.kept.push_back(&far.fresh.back());
    }
}
} // namespace

void BoxShapePairs::updateShapes(const std::vector<Body>& bodies) {
    size_t n = 0;
    for (const auto& b : bodies) if (b.shape) n += size_t(b.partCount());
    shapes_.resize(n);
    inner_.resize(n);
    first_.resize(bodies.size()+1);
    firstExtent_.assign(bodies.size(),std::numeric_limits<Real>::max());
    outer_.assign(bodies.size(),0);
    radii_.resize(n);
    owners_.clear();
    owners_.reserve(n);
    bool resizedShape = false;
    for (size_t i = 0; i < bodies.size(); ++i) {
        const Body& b = bodies[i];
        first_[i] = int(owners_.size());
        if (!b.shape) continue;
        for (int part = 0; part < b.partCount(); ++part) {
            const size_t k = owners_.size();
            const ConvexShape* was = shapes_[k].shape.get();
            setShape(shapes_[k], b, part);
            recordExtent(k,was,radii_[k]);
            firstExtent_[i] = std::min(firstExtent_[i],inner_[k]);
            outer_[i] = std::max(outer_[i],(shapes_[k].position-b.position).length()+shapes_[k].boundingRadius());
            const Real radius = shapes_[k].shape ? shapes_[k].shape->radius : 0;
            resizedShape |= radii_[k] != radius;
            radii_[k] = radius;
            owners_.emplace_back(int(i), part);
        }
    }
    first_.back() = int(owners_.size());
    if (resizedShape) { tree_ = {}; apart_ = {}; }
}

StepArray<BoxShapePairs::Candidate> BoxShapePairs::candidates(const std::vector<Body>& bodies, const JointSet& joints) {
    const StepArray<Real> reach(shapes_.size(), kSpeculation + kContactDistance);
    const auto bounds = [&](int i, Real slack) { return expanded(shapes_[i],slack); };
    const auto& neighbors = tree_.update(shapes_, reach, bounds);
    blocked_ = excluded(joints);
    StepArray<Candidate> result;
    result.reserve(neighbors.size());
    for (const auto& [a,b] : neighbors) {
        const auto [i,p] = owners_[a];
        const auto [j,q] = owners_[b];
        if (i == j || (bodies[i].isStatic() && bodies[j].isStatic()) || !touches(bodies[i].filter,bodies[j].filter)) continue;
        if (std::binary_search(blocked_.begin(),blocked_.end(),std::make_pair(i,j))) continue;
        result.push_back({{i,j,p,q},a,b});
    }
    std::sort(result.begin(),result.end(),[](const auto& a,const auto& b){ return a.key < b.key; });
    return result;
}

void BoxShapePairs::collect(const std::vector<Body>& bodies, const JointSet& joints,
                           const std::vector<BoxContactMemory>& memory, Real boundary, std::vector<ContactPair>& pairs) {
    updateShapes(bodies);
    const auto work = candidates(bodies,joints);
    const boxstep::RecycledContacts recycled(memory,bodies);
    Distant far(work.size());
    size_t cursor = 0;
    pairs.clear();
    pairs.reserve(memory.size());
    for (const auto& candidate : work) {
        const auto& key = candidate.key;
        while (cursor < memory.size() && memory[cursor].key < key) ++cursor;
        if (cursor < memory.size() && memory[cursor].key == key) {
            auto& pair = pairs.emplace_back();
            if (recycled.recover(cursor, key, pair)) { pair.reach = kSpeculation; continue; }
            pairs.pop_back();
        }
        examine(key, shapes_[candidate.a], shapes_[candidate.b], boundary, apart_, far, pairs);
    }
    apart_.replace(far.kept);
}
} // namespace kp
