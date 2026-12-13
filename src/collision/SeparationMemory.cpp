#include <collision/SeparationMemory.h>

#include <algorithm>

namespace kp {

namespace {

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

const SeparationMemory::Entry* SeparationMemory::holding(const Key& key, const Body& a, const Body& b, Real farther, size_t* at, StepArray<Entry>& fresh,
                                                         Real* margin) const {
    const size_t place = seekEntry(m_entries, key, at, [](const Entry& entry, const EntryKey& wanted) { return entry.key < wanted; });
    if (place == m_entries.size()) return nullptr;
    const auto known = m_entries.begin() + std::ptrdiff_t(place);
    if (known->key != key || known->shapeA != a.shape.get() || known->shapeB != b.shape.get()) return nullptr;
    const Real drift = ((a.position - known->positionA) - (b.position - known->positionB)).length() + rotationChord(a.orientation, known->orientationA) * known->radiusA +
                       rotationChord(b.orientation, known->orientationB) * known->radiusB;
    if (known->bound - drift > farther + gjk::kBeyondMargin) return margin ? (*margin = known->bound - drift - farther, &*known) : &*known;
    Real bound = 0;
    if (!(known->axis.dot(known->axis) > 0) || !holdsAlong(*known, a, b, farther, &bound)) return nullptr;
    fresh.push_back(entryOf(key, a, b, {bound, known->axis}));
    return margin ? (*margin = bound - farther, &fresh.back()) : &fresh.back();
}

std::pair<const SeparationMemory::Entry*, const SeparationMemory::Entry*> SeparationMemory::range(int a, int b) const {
    const std::pair<int, int> wanted{a, b};
    const auto before = [](const Entry& entry, const std::pair<int, int>& pair) { return entry.key[0] != pair.first ? entry.key[0] < pair.first : entry.key[1] < pair.second; };
    const auto after = [](const std::pair<int, int>& pair, const Entry& entry) { return pair.first != entry.key[0] ? pair.first < entry.key[0] : pair.second < entry.key[1]; };
    const auto first = std::lower_bound(m_entries.begin(), m_entries.end(), wanted, before);
    const auto last = std::upper_bound(first, m_entries.end(), wanted, after);
    return {m_entries.data() + (first - m_entries.begin()), m_entries.data() + (last - m_entries.begin())};
}

void SeparationMemory::replace(const StepArray<const Entry*>& entries) {
    m_next.clear(), m_next.reserve(entries.size());
    for (const Entry* entry : entries) m_next.push_back(*entry);
    m_entries.swap(m_next);
}

SeparationMemory::Entry SeparationMemory::entryOf(const Key& key, const Body& a, const Body& b, const FarBound& bound) {
    return {key, a.shape.get(), b.shape.get(), bound.distance, a.position, b.position, a.orientation, b.orientation, a.boundingRadius(), b.boundingRadius(), bound.axis};
}

} // namespace kp
