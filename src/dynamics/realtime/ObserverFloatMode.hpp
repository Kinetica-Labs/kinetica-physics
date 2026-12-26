#pragma once
// Шаг считает в особом режиме чисел: слишком малые float в нём равны нулю (FloatEnvironment.hpp). Прибор,
// наблюдающий за кадром, этого замечать не должен: на время его вызова возвращается режим того, кто позвал шаг.

#include "threads/FloatEnvironment.hpp"
#include "dynamics/StepStage.hpp"

namespace kp {

// Наблюдатель, который зовёт observer в режиме чисел из mode.previous() и по выходу, в том числе по исключению,
// возвращает режим шага. Хранит ссылки на оба аргумента: живёт не дольше кадра.
inline StageObserver inCallersFloatMode(const ScopedFloatControl& mode, const StageObserver& observer) {
    if (!observer) return {};
    return [&mode, &observer](StepStage stage) {
        const ScopedFloatControl callersMode(mode.previous());
        observer(stage);
    };
}

} // namespace kp
