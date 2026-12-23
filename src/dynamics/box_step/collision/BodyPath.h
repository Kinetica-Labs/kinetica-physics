#pragma once
// Путь тела за кадр: когда оно быстрое и на сколько поворот сдвигает его точки.

#include <math/Vector3.h>

namespace kp::boxstep {

constexpr Real kFastShare = Real(0.5); // доля меньшей полутолщины тела: за кадр дальше — быстрое, его путь проверяется на удар

// Наибольший сдвиг точек рамки half вокруг центра масс при повороте на малый вектор turn (в осях рамки), по осям, м.
inline Vector3 turnReach(Vector3 turn, Vector3 half)
{
    const Vector3 t{abs(turn.x), abs(turn.y), abs(turn.z)};
    return {t.y * half.z + t.z * half.y, t.z * half.x + t.x * half.z, t.x * half.y + t.y * half.x};
}

} // namespace kp::boxstep
