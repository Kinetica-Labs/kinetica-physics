#pragma once
// Тяжёлое на лёгком: проходы по касаниям не доносят вес тяжёлого тела до земли через лёгкое, и опору под
// ним решает отдельный проход. В подшаге он идёт после проходов по касаниям и до сдвига поз
// (FrameSolver::substep).

#include "ContactList.hpp"

namespace kp {

// Выбирает касания-опоры, где верхнее тело вместе с теми, кто на нём стоит, весит не меньше ratio масс
// лёгкого тела пары. Идёт от земли вверх; up — единичный вектор навстречу тяжести.
StepArray<int> planSupports(const ContactList& list, Float3 up, float ratio);
// Проход по выбранным опорам: у верхнего тела гасится скорость сближения с опорой, как если бы она была
// неподвижной.
void applySupports(const ContactList& list, const StepArray<int>& supports, StepArray<BodyState>& states, Float3 up);

} // namespace kp
