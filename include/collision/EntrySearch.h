#pragma once
// Поиск записи памяти (ManifoldMemory, SeparationMemory) по ключу {тело a, тело b, часть a, часть b} в массиве, упорядоченном по ключам.

#include <algorithm>
#include <array>
#include <vector>

namespace kp {

using EntryKey = std::array<int, 4>;
constexpr size_t kNoPlace = size_t(-1);

// Место первой записи с ключом не меньше key. Пары частей двух тел проверяются по возрастанию ключей, поэтому место, где кончился
// прошлый поиск, не дальше нынешнего: от него идём вперёд, а бинарный поиск нужен раз на пару тел — вместо одиннадцати шагов по
// записям в сотни байт, каждый в другой строке кэша. at (если задан) хранит это место между вызовами, kNoPlace — прошлого нет;
// если запись перед ним не меньше key, порядок нарушен, и поиск начинается заново.
// before(entry, key) — запись раньше ключа.
template <class Entry, class Before> size_t seekEntry(const std::vector<Entry>& entries, const EntryKey& key, size_t* at, Before before) {
    size_t place = at ? *at : kNoPlace;
    if (place > entries.size() || (place > 0 && !before(entries[place - 1], key))) place = size_t(std::lower_bound(entries.begin(), entries.end(), key, before) - entries.begin());
    else
        while (place < entries.size() && before(entries[place], key)) ++place;
    if (at) *at = place;
    return place;
}

} // namespace kp
