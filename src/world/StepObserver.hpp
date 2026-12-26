#pragma once
// Прибор снаружи шага: таймер, счётчик энергии, рисование. Мир зовёт его после каждой стадии (World::observer), а
// сама физика о приборах не знает.

#include "collision/ContactPair.hpp"
#include "dynamics/ContactForces.hpp"
#include "dynamics/StepStage.hpp"

#include <vector>

namespace kp {

class RealtimeStep;
class World;

class StepObserver {
public:
    virtual ~StepObserver() = default;
    virtual void after(StepStage stage, const World& world) = 0;

    // Внутренности последнего шага. Ссылки годятся до следующего.

    // Пары тел с точками касания: у основного шага — касания кадра.
    // Точный шаг пар не хранит.
    static const std::vector<ContactPair>& contactPairs(const World& world);
    static const RealtimeStep& realtimeStep(const World& world);
};

} // namespace kp
