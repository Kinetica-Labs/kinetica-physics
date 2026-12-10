#include <collision/SeparationMemory.h>

#include <algorithm>

namespace kp {

namespace {

// χ = 2 sin(θ/2) — удвоенная длина векторной части кватерниона поворота с записи.
Real chord(const Quaternion& now, const Quaternion& then) {
    const Quaternion turn = now * then.conjugate();
    return 2 * Vector3{turn.x, turn.y, turn.z}.length();
}

} // namespace

const SeparationMemory::Entry* SeparationMemory::holding(const Key& key, const Body& a, const Body& b, Real farther, size_t* at) const {
    const size_t place = seekEntry(entries_, key, at, [](const Entry& entry, const EntryKey& wanted) { return entry.key < wanted; });
    if (place == entries_.size()) return nullptr;
    const auto known = entries_.begin() + std::ptrdiff_t(place);
    if (known->key != key || known->shapeA != a.shape.get() || known->shapeB != b.shape.get()) return nullptr;
    const Real drift = ((a.position - known->positionA) - (b.position - known->positionB)).length() + chord(a.orientation, known->orientationA) * known->radiusA +
                       chord(b.orientation, known->orientationB) * known->radiusB;
    return known->bound - drift > farther + gjk::kBeyondMargin ? &*known : nullptr;
}

SeparationMemory::Entry SeparationMemory::entryOf(const Key& key, const Body& a, const Body& b, Real bound) {
    return {key, a.shape.get(), b.shape.get(), bound, a.position, b.position, a.orientation, b.orientation, a.boundingRadius(), b.boundingRadius()};
}

} // namespace kp
