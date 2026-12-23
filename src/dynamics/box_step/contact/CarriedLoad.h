#pragma once
// Импульсы касания с прошлого кадра. Точки те же — у каждой прежний импульс. Точки сменились — сила, место её приложения и момент вокруг
// нормали от номеров точек не зависят: по новым точкам они раскладываются заново, и уравновешенное тело остаётся уравновешенным.

#include <dynamics/box_step/Contact.h>
#include <math/Quaternion.h>

namespace kp::boxstep {

// Пара с начала прошлого кадра: повороты тел и нынешнее место центра масс B от центра масс A, м.
struct PairMove {
    Quaternion turnA, turnB;
    Vector3 between;
};

void inheritLoad(Contact& contact, const Contact& before, const PairMove& move);

} // namespace kp::boxstep
