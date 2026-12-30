#pragma once
// Кто с кем не сталкивается.
//
// Тела a и b не касаются, если в a.ignores есть бит из b.marks или в b.ignores — из a.marks, а
// также если у них одна группа group > 0 (звенья одного робота). Нули — тело касается всего. Как
// b3Filter у Box3D (categoryBits, maskBits, groupIndex), но маска записана исключением: так нули
// по умолчанию и значат «касается всего», и ни один бит не уходит на это умолчание.

//
// Датчик (isSensor) не толкает никого и лучам не виден: он только замечает тех, кого пропустили метки и группа
// (world/SensorTracker.hpp). Дверь, финиш, захват робота.

#include <cstdint>

namespace kp {

struct CollisionFilter {
    std::uint64_t marks = 0, ignores = 0;
    int group = 0;
    bool isSensor = false;

    bool operator==(const CollisionFilter& other) const {
        return marks == other.marks && ignores == other.ignores && group == other.group && isSensor == other.isSensor;
    }
};

// Пропускают ли друг друга метки и группа.
inline bool matches(const CollisionFilter& a, const CollisionFilter& b) {
    return !(a.ignores & b.marks) && !(b.ignores & a.marks) && !(a.group > 0 && a.group == b.group);
}
// Сталкиваются ли тела.
inline bool touches(const CollisionFilter& a, const CollisionFilter& b) {
    return !a.isSensor && !b.isSensor && matches(a, b);
}

} // namespace kp
