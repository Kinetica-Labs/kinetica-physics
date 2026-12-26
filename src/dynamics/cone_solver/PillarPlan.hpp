#pragma once
// Какие касания складываются в высокие столбики, которые решаются точным блоком (Pillars).

#include "dynamics/sequential_impulse/ContactList.hpp"
#include "threads/FrameScheduler.hpp"

namespace kp {

// Для каждого касания — столбик, то есть его нижнее тело, или −1. Пусто — столбиков нет. exact — ответ
// planConeIslands: эти касания и так решаются точно. up — вектор против тяжести; h — подшаг, с.
StepArray<int> planPillars(const ContactList& list, const StepArray<BodyState>& states, const StepArray<int>& exact,
                           Float3 up, float h, const StageRunner& runner);

} // namespace kp
