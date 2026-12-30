#pragma once
// Отсев пар: какие соседи за этот кадр точно не встретятся. Соседей у кучи в несколько раз больше, чем касаний,
// поэтому отсев дешёвый и считает во float: рамки, запас зазора с прошлого расчёта, запреты.

#include "Neighbours.hpp"
#include "PartPlacement.hpp"

namespace kp {

struct PairCulling {
    const PartPlacement& placement;
    const std::vector<std::pair<int, int>>& jointed; // пары тел, которым сочленение запрещает касаться; по возрастанию

    // Номера пар участка, которые за кадр могут сойтись.
    StepArray<size_t> meetingIndices(Neighbours::Range pairs) const;
    // Разрешено ли частям касаться: хоть у одной есть масса, фильтры пропускают, сочленение не запрещает.
    bool isAllowed(const Neighbours::Pair& pair) const;
};

// Запоминает пару, которую расчёт нашёл врозь на gap, м: где были центры и сколько запаса у неё осталось. Пока
// запаса хватает, meetingIndices её пропускает.
void rememberApart(Neighbours::Pair& pair, Real gap, const PartPlacement& placement);

} // namespace kp
