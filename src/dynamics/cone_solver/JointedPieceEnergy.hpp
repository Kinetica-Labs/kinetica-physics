#pragma once
// Учёт энергии куска с сочленениями. Сочленения работы не совершают, поэтому энергия вправе измениться лишь на работу
// сил, касаний, упоров и сопротивления среды. Остальное — ошибка схемы (LinkageEnergy.hpp): прибыль копится от кадра к
// кадру в сочленениях и сверх предела снимается со скоростей, а потеря возвращается.

#include "ConeFrame.hpp"
#include "IslandGraph.hpp"

namespace kp {

struct ConeBody;

// Работа касаний, упоров и сопротивления среды за кадр, Дж. isWhole — посчитана вся: иначе потерю не вернуть, она может
// быть честной.
struct OutsideWork {
    Real energy;
    bool isWhole;
};

// Кадр куска решён: в solved — найденные скорости его тел, в состояниях кадра — ещё прежние скорости и уже новые позы.
void correctEnergy(const ConeFrame& frame, const IslandGraph& island, const Piece& piece, const OutsideWork& outside,
                   StepArray<ConeBody>& solved);

} // namespace kp
