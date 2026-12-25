#pragma once
// Плечи сил опоры и трения во второй половине толчка (ExactStep::move):
// за отрезок точка касания ушла вместе с телами.

#include <math/StepMemory.h>
#include <collision/ContactPair.h>
#include <dynamics/ContactForces.h>
#include "Rate.h"

#include <vector>

namespace kp {

// Поправки моментов сил пар, Н·м, по телам: bodies — тела в конце отрезка, start — их позы в начале, где
// найдены силы forces. Точка приложения силы F ушла на p, центр масс тела — на c: момент меняется на (p −
// c) × F. Момент импульса пары цел при любом p (proofs/half_kick_keeps_momenta.smt2), а от p зависит
// энергия: у верного p сила опоры работы не совершает.
StepArray<Rate> leverRates(const std::vector<Body>& bodies, const StepArray<Transform>& start,
                           const std::vector<ContactPair>& pairs, const ContactForces& forces);

// Меняется ли нормаль пары плавно, пока тела катятся. У вершины на ребре она —
// направление зазора в 0,05 мм: сдвиг на столько же поворачивает её на 45°, и
// сила, повёрнутая за ней, за кадр усиливает сдвиг в десятки раз.
bool normalIsSmooth(const ContactManifold& manifold, const Body& a, const Body& b);

} // namespace kp
