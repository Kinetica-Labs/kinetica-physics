#pragma once
// Столбики в островах, которые решают проходы.
//
// Проход передаёт силу на одно тело за раз, и высокий столбик для него — гибкий прут: он клонится и
// раскачивается сам. Через лёгкое тело проходы не доносят до земли и вес тяжёлого: тонна вдавливает кубики
// в пол. Поэтому касания столбика решаются одним блоком. В каждом подшаге, после проходов, они
// решаются точно и вместе (ConePiece), а касания с соседями остаются проходам. Это блочный метод
// Гаусса — Зейделя.

#include "dynamics/sequential_impulse/ContactList.hpp"
#include "dynamics/sequential_impulse/SubstepSettings.hpp"
#include "threads/FrameScheduler.hpp"

#include <memory>

namespace kp {

// Какие касания складываются в столбики, высокие или перегруженные (PillarPlan.cpp).
// Для каждого касания — столбик, то есть его нижнее тело, или −1. Пусто — столбиков нет. exact — ответ
// planConeIslands: эти касания и так решаются точно. up — вектор против тяжести; h — подшаг, с;
// supportRatio — с какого отношения масс столбик перегружен (StepSettings::supportRatio).
StepArray<int> planPillars(const ContactList& list, const StepArray<BodyState>& states, const StepArray<int>& exact,
                           Float3 up, float h, float supportRatio, const StageRunner& runner);

// Столбики кадра. В каждом подшаге сначала зовётся applyWarmStart, затем работают проходы, затем зовётся
// solveContacts; после последнего подшага — finishFrame.
struct Pillars {
    virtual ~Pillars() = default;
    virtual void applyWarmStart(const StageRunner& runner) = 0; // импульсы прошлого подшага — скоростям тел
    virtual void solveContacts(const StageRunner& runner) = 0;  // при скоростях, которые дали проходы
    virtual void finishFrame(const StageRunner& runner) = 0;    // после подшагов: импульсы — в касания
};

// pillarOf — ответ planPillars: нижнее тело столбика, которому принадлежит касание, или −1.
std::unique_ptr<Pillars> makePillars(ContactList& list, const StepArray<int>& pillarOf, const std::vector<Body>& bodies,
                                     StepArray<BodyState>& states, const SubstepSettings& step, float maxSpin,
                                     int substeps);

} // namespace kp
