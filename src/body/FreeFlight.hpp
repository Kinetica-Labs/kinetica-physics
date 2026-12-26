#pragma once
// Свободный полёт тела внутри кадра. Время t идёт от начала кадра, с; сдвиг и поворот считаются от позы начала
// кадра, как в BodyState.
//
// Удар в миг t меняет скорости, но не позу. Полёт после него записан так, будто тело с самого начала кадра летело
// уже с новыми скоростями, но из другого места — из того, откуда к мигу t пришло бы в точку удара. Поэтому решатель
// об ударах внутри кадра не знает: он двигает тело весь кадр с новыми скоростями, и оно оказывается там, куда
// прилетело бы после настоящего удара. Делить кадр на части не нужно.
//
// Тело на сочленении переставить нельзя: связь потянула бы его назад. Оно и летит с новыми скоростями с начала
// кадра, со своего места. Соседа такое тело встречает раньше, чем на самом деле, и его удар должен войти в этот же
// кадр.

#include "math/Quaternion.hpp"
#include "math/Vector3.hpp"

namespace kp {

struct FreeFlight {
    Vector3 velocity, spin; // м/с и рад/с, в начале кадра
    Vector3 shift;          // м
    Quaternion turn;
    Vector3 acceleration; // м/с²
    bool isJointed = false;

    Vector3 velocityAt(Real t) const { return velocity + t * acceleration; }
    Vector3 shiftAt(Real t) const { return shift + t * velocity + (t * t / 2) * acceleration; }
    Quaternion turnAt(Real t) const { return t > 0 ? Quaternion::fromRotationVector(t * spin) * turn : turn; }

    // С мига t тело летит с новыми скоростями; поза в этот миг прежняя, если тело не на сочленении.
    void resumeAt(Real t, Vector3 newVelocity, Vector3 newSpin) {
        if (isJointed) {
            velocity = newVelocity - t * acceleration;
            spin = newSpin;
            return;
        }
        const Vector3 shiftNow = shiftAt(t);
        const Quaternion turnNow = turnAt(t);
        velocity = newVelocity - t * acceleration;
        spin = newSpin;
        shift = shiftNow - t * velocity - (t * t / 2) * acceleration;
        turn = (Quaternion::fromRotationVector(-t * spin) * turnNow).unit();
    }
};

} // namespace kp
