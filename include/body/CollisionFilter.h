#pragma once
// Кто с кем не сталкивается. Простые данные без указателей: фильтр тела копируется на устройство как есть, и правило
// ниже одно у процессора и у карты.
//
// Тела a и b не касаются, если в a.ignores есть бит из b.marks или в b.ignores — из a.marks, а также если у них одна
// группа group > 0 (звенья одного робота). Нули — тело касается всего. Как b3Filter у Box3D (categoryBits, maskBits,
// groupIndex), но маска записана исключением: так нули по умолчанию и значат «касается всего», и ни один бит не уходит
// на это умолчание.

#include <cstdint>

namespace kp {

struct CollisionFilter {
    std::uint64_t marks = 0, ignores = 0;
    int group = 0;
};

inline bool touches(const CollisionFilter& a, const CollisionFilter& b) {
    return !(a.ignores & b.marks) && !(b.ignores & a.marks) && !(a.group > 0 && a.group == b.group);
}

} // namespace kp
