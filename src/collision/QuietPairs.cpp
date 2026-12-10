#include <collision/QuietPairs.h>

#include <algorithm>

namespace kp {

const QuietPairs::Entry* QuietPairs::find(int i, int j, const Body& a, const Body& b) const {
    const auto before = [](const Entry& entry, const std::pair<int, int>& wanted) { return entry.a != wanted.first ? entry.a < wanted.first : entry.b < wanted.second; };
    const auto at = std::lower_bound(entries_.begin(), entries_.end(), std::pair<int, int>{i, j}, before);
    if (at == entries_.end() || at->a != i || at->b != j) return nullptr;
    const bool same = at->shapeA == a.shape.get() && at->shapeB == b.shape.get() && at->partsA == a.parts.get() && at->partsB == b.parts.get();
    return same ? &*at : nullptr;
}

bool QuietPairs::holds(const Entry& entry, const Body& a, const Body& b, Real reachUpper) {
    const Real drift = ((a.position - entry.positionA) - (b.position - entry.positionB)).length() + rotationChord(a.orientation, entry.orientationA) * entry.radiusA +
                       rotationChord(b.orientation, entry.orientationB) * entry.radiusB;
    return entry.slack - drift - std::max(Real(0), reachUpper - entry.reach) > gjk::kBeyondMargin;
}

QuietPairs::Entry QuietPairs::entryOf(int i, int j, const Body& a, const Body& b, Real slack, Real reach) {
    return {i, j, a.shape.get(), b.shape.get(), a.parts.get(), b.parts.get(), slack, reach, a.position, b.position, a.orientation, b.orientation,
            a.boundingRadius(), b.boundingRadius(), 0, 0};
}

void QuietPairs::replace(const StepArray<Kept>& kept) {
    nextEntries_.clear(), nextPool_.clear();
    nextEntries_.reserve(kept.size());
    for (const Kept& one : kept) {
        Entry entry = *one.entry;
        entry.first = nextPool_.size(), entry.count = one.count;
        nextPool_.insert(nextPool_.end(), one.parts, one.parts + one.count);
        nextEntries_.push_back(entry);
    }
    entries_.swap(nextEntries_), pool_.swap(nextPool_);
}

} // namespace kp
