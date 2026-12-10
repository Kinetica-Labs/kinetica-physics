#include <collision/SeparationMemory.h>

#include <algorithm>

namespace kp {

namespace {

// χ = 2 sin(θ/2) — удвоенная длина векторной части кватерниона поворота с записи.
Real chord(const Quaternion& now, const Quaternion& then) {
    const Quaternion turn = now * then.conjugate();
    return 2 * Vector3{turn.x, turn.y, turn.z}.length();
}

// Пара всё ещё разделена опорной плоскостью записи (GJK, descend): вся разность ядер лежит по ту сторону плоскости через опорную точку
// w = support(−axis) с нормалью axis, то есть не ближе axis·w / |axis| к началу координат — при любых позах, ось лишь должна оставаться
// разделяющей. Условие то же, что у выхода GJK по beyond, поэтому такую пару полный поиск отверг бы и заново.
bool holdsAlong(const SeparationMemory::Entry& known, const Body& a, const Body& b, Real farther, Real* bound) {
    const Vector3 axis = known.axis;
    const Transform toB = a.pose().relative(b.pose());
    const Real along = axis.dot(a.shape->support(-1 * axis) - toB.point(b.shape->support(toB.localDirection(axis))));
    const Real apart = farther + a.shape->radius + b.shape->radius + gjk::kBeyondMargin;
    if (!(along > 0 && along * along > apart * apart * axis.dot(axis))) return false;
    return *bound = along / axis.length() - a.shape->radius - b.shape->radius, true;
}

} // namespace

const SeparationMemory::Entry* SeparationMemory::holding(const Key& key, const Body& a, const Body& b, Real farther, size_t* at, StepArray<Entry>& fresh) const {
    const size_t place = seekEntry(entries_, key, at, [](const Entry& entry, const EntryKey& wanted) { return entry.key < wanted; });
    if (place == entries_.size()) return nullptr;
    const auto known = entries_.begin() + std::ptrdiff_t(place);
    if (known->key != key || known->shapeA != a.shape.get() || known->shapeB != b.shape.get()) return nullptr;
    const Real drift = ((a.position - known->positionA) - (b.position - known->positionB)).length() + chord(a.orientation, known->orientationA) * known->radiusA +
                       chord(b.orientation, known->orientationB) * known->radiusB;
    if (known->bound - drift > farther + gjk::kBeyondMargin) return &*known;
    Real bound = 0;
    if (!(known->axis.dot(known->axis) > 0) || !holdsAlong(*known, a, b, farther, &bound)) return nullptr;
    fresh.push_back(entryOf(key, a, b, {bound, known->axis}));
    return &fresh.back();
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
