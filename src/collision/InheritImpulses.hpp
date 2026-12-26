#pragma once
// Перенос импульсов касания из прошлого кадра в нынешний (тёплый старт). Если точки те же — у каждой её
// прежний импульс. Если точки сменились, сила в целом остаётся: её величина, точка приложения и момент вокруг
// нормали от номеров точек не зависят, поэтому по новым точкам она раскладывается заново, и уравновешенное
// тело остаётся уравновешенным.

#include "collision/narrowphase/Contact.hpp"
#include "math/Quaternion.hpp"

namespace kp {

// Что пара сделала с начала прошлого кадра: повороты тел и нынешнее место центра масс B от центра масс A.
struct PairMove {
    Quaternion rotationA, rotationB;
    Vector3 between; // м
};

// Переносит в contact импульсы касания previous той же пары.
void inheritImpulses(Contact& contact, const Contact& previous, const PairMove& move);

} // namespace kp
