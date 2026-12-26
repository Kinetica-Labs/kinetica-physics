#pragma once
// Стадии шага мира. Наблюдатель (World::observer) получает управление после каждой: по ним приборы
// считают время и энергию, а физика о приборах не знает.

#include <functional>

namespace kp {

// Точный шаг, на каждом отрезке по порядку: Separation, Impact, Forces, Motion.
// Основной шаг: Pairs — поиск касаний; Contacts — раздача импульсов и разбор по островам; затем в каждом подшаге
// Forces, WarmStart, Normals, Friction, Motion; в конце Memory — скорости и импульсы записаны в тела. Посреди
// шага скорости живут в решателе: наблюдателю до Memory они не видны.
enum class StepStage {
    Separation,
    Impact,
    Forces,
    Motion,
    Pairs,
    Contacts,
    WarmStart,
    Normals,
    Friction,
    Memory
};

using StageObserver = std::function<void(StepStage)>;
inline void notify(const StageObserver& observer, StepStage stage) {
    if (observer) observer(stage);
}

} // namespace kp
