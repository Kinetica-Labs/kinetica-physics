#pragma once
// Ключ записи о паре частей двух тел: {тело a, тело b, часть a, часть b}. Касания и пары идут по возрастанию
// ключа, поэтому касание той же пары в прошлом кадре находится одним проходом по обоим спискам.

#include <array>
#include <cstddef>
#include <cstdint>

namespace kp {

using EntryKey = std::array<int, 4>;

// Пара номеров ключа одним числом: тела (half 0) или части (half 1). Номера неотрицательны, поэтому пара
// укладывается в беззнаковое 64-битное число, и ключи сравниваются без memcmp и без ветвления по каждому номеру.
inline std::uint64_t packedPair(const EntryKey& key, int half) {
    return std::uint64_t(std::uint32_t(key[2 * half])) << 32 | std::uint32_t(key[2 * half + 1]);
}

inline bool sameKey(const EntryKey& left, const EntryKey& right) {
    return ((packedPair(left, 0) ^ packedPair(right, 0)) | (packedPair(left, 1) ^ packedPair(right, 1))) == 0;
}

// Порядок как у пары (тела, части): сначала сравниваются тела, при равенстве — части.
inline bool earlierKey(const EntryKey& left, const EntryKey& right) {
    const std::uint64_t leftBodies = packedPair(left, 0);
    const std::uint64_t rightBodies = packedPair(right, 0);
    return leftBodies != rightBodies ? leftBodies < rightBodies : packedPair(left, 1) < packedPair(right, 1);
}

} // namespace kp
