#pragma once
// Путь тела за кадр: когда оно считается быстрым, на сколько поворот сдвигает его точки и на каком зазоре
// путь кончается.

#include "math/Vector3.hpp"

namespace kp {

// Доля меньшей полутолщины тела: прошедшее за кадр дальше — быстрое, и его путь проверяется на удар
// (ContinuousCollision.cpp).
constexpr Real kFastShare = Real(0.5);

// м, B3_LINEAR_SLOP у Box3D: на таком зазоре путь быстрого тела кончается (ContinuousCollision.cpp), а его
// четверть — на сколько сосед остановленного тела вправе зайти глубже (FrameEnd.cpp).
constexpr Real kLinearSlop = 0.005;

// Наибольший сдвиг точки бруска с полуразмерами half от поворота вокруг центра масс на малый вектор turn, по
// каждой оси бруска, м. Вектор turn задан в осях бруска; точка (x, y, z) сдвигается на turn × (x, y, z).
inline Vector3 boxRotationShift(Vector3 turn, Vector3 half) {
    const Vector3 t{abs(turn.x), abs(turn.y), abs(turn.z)};
    return {t.y * half.z + t.z * half.y, t.z * half.x + t.x * half.z, t.x * half.y + t.y * half.x};
}

} // namespace kp
