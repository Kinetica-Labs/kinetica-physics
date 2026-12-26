#pragma once
// Касание в осях решателя: его точки и импульсы, которые оно держало в конце прошлого кадра. С них решение начинается
// (тёплый старт).

#include "collision/narrowphase/Contact.hpp"
#include "math/RealLanes.hpp"

namespace kp {

struct ContactSnapshot {
    Vector3 axes[3]; // нормаль и две касательные
    Lanes3 armA, armB;
    Lanes3 impulse; // Н·с: x — нормальный, y и z — трение вдоль касательных
    Lanes separation{}, live{};
    Lanes y{}, z{};                // координаты точек вдоль касательных, от центра тела A
    Real middleY = 0, middleZ = 0; // центр касания вдоль касательных
};

ContactSnapshot snapshotOf(const Contact& contact);

template<class Vec> void setLane(Lanes3& to, int lane, const Vec& from) {
    to.x[lane] = from.x;
    to.y[lane] = from.y;
    to.z[lane] = from.z;
}

} // namespace kp
