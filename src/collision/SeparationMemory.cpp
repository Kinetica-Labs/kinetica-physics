#include <collision/SeparationMemory.h>

#include <algorithm>

namespace kp {

namespace {

// Пара всё ещё разделена опорной плоскостью записи (GJK, descend): вся разность ядер лежит по ту сторону плоскости через опорную точку
// w = support(−axis) с нормалью axis, то есть не ближе axis·w / |axis| к началу координат — при любых позах, ось лишь должна оставаться
// разделяющей. Условие то же, что у выхода GJK по beyond, поэтому такую пару полный поиск отверг бы и заново.
bool holdsAlong(const SeparationMemory::Entry& known, const Body& a, const Body& b, Real farther, Real horizon, Real* bound) {
    const Vector3 axis = known.axis;
    const Transform poseA = a.pose(), toB = poseA.relative(b.pose());
    const Real along = axis.dot(a.shape->support(-1 * axis) - toB.point(b.shape->support(toB.localDirection(axis))));
    Real lower = along;
    if (horizon > 0) {
        const Vector3 va = a.linearVelocity(), vb = b.linearVelocity();
        lower = gjk::SweptProjection{poseA.localDirection(horizon * (va - vb))}(along, axis);
        farther = std::max(kContactDistance, farther - horizon * (va.length() + vb.length()));
    }
    const Real apart = farther + a.shape->radius + b.shape->radius + gjk::kBeyondMargin;
    if (!(lower > 0 && lower * lower > apart * apart * axis.dot(axis))) return false;
    return *bound = along / axis.length() - a.shape->radius - b.shape->radius, true;
}

} // namespace

const SeparationMemory::Entry* SeparationMemory::holding(const Key& key, const Body& a, const Body& b, Real farther, size_t* at, StepArray<Entry>& fresh,
                                                         Real* margin) const {
    return holding(key, a, b, farther, at, fresh, margin, 0);
}

const SeparationMemory::Entry* SeparationMemory::holding(const Key& key, const Body& a, const Body& b, Real farther, size_t* at, StepArray<Entry>& fresh,
                                                         Real* margin, Real horizon) const {
    const size_t place = seekEntry(entries_, key, at, [](const Entry& entry, const EntryKey& wanted) { return entry.key < wanted; });
    if (place == entries_.size()) return nullptr;
    const auto known = entries_.begin() + std::ptrdiff_t(place);
    if (known->key != key || known->shapeA != a.shape.get() || known->shapeB != b.shape.get()) return nullptr;
    const Real drift = ((a.position - known->positionA) - (b.position - known->positionB)).length() + rotationChord(a.orientation, known->orientationA) * known->radiusA +
                       rotationChord(b.orientation, known->orientationB) * known->radiusB;
    if (known->bound - drift > farther + gjk::kBeyondMargin) return margin ? (*margin = known->bound - drift - farther, &*known) : &*known;
    Real bound = 0;
    if (!(known->axis.dot(known->axis) > 0) || !holdsAlong(*known, a, b, farther, horizon, &bound)) return nullptr;
    fresh.push_back(entryOf(key, a, b, {bound, known->axis}));
    return margin ? (*margin = bound - farther, &fresh.back()) : &fresh.back();
}

std::pair<const SeparationMemory::Entry*, const SeparationMemory::Entry*> SeparationMemory::range(int a, int b) const {
    const std::pair<int, int> wanted{a, b};
    const auto before = [](const Entry& entry, const std::pair<int, int>& pair) { return entry.key[0] != pair.first ? entry.key[0] < pair.first : entry.key[1] < pair.second; };
    const auto after = [](const std::pair<int, int>& pair, const Entry& entry) { return pair.first != entry.key[0] ? pair.first < entry.key[0] : pair.second < entry.key[1]; };
    const auto first = std::lower_bound(entries_.begin(), entries_.end(), wanted, before);
    const auto last = std::upper_bound(first, entries_.end(), wanted, after);
    return {entries_.data() + (first - entries_.begin()), entries_.data() + (last - entries_.begin())};
}

void SeparationMemory::replace(const StepArray<const Entry*>& entries) {
    next_.clear(), next_.reserve(entries.size());
    for (const Entry* entry : entries) next_.push_back(*entry);
    entries_.swap(next_);
}

SeparationMemory::Entry SeparationMemory::entryOf(const Key& key, const Body& a, const Body& b, const FarBound& bound) {
    return {key, a.shape.get(), b.shape.get(), bound.distance, a.position, b.position, a.orientation, b.orientation, a.boundingRadius(), b.boundingRadius(), bound.axis};
}

} // namespace kp
