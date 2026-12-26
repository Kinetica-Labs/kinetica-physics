#pragma once
// Касание двух брусков, найденное посреди кадра, по нынешним позам тел (PieceContacts.cpp).

#include "body/BodyState.hpp"
#include "collision/narrowphase/Contact.hpp"
#include "body/Body.hpp"
#include "memory/StepMemory.hpp"

#include <vector>

namespace kp {

// Что пара тел прошла с начала кадра.
struct PairTravel {
    Quaternion turnA, turnB;
    Vector3 shift; // м: сдвиг центра масс B относительно A

    PairTravel(const BodyState& a, const BodyState& b);
    Vector3 startArmA(Vector3 arm) const { return turnA.rotateInverse(arm); }
    Vector3 startArmB(Vector3 arm) const { return turnB.rotateInverse(arm); }
    // Сдвиг точки B относительно точки A с начала кадра, м; плечи — нынешние.
    Vector3 pointShift(Vector3 armA, Vector3 armB) const {
        return shift + (armB - startArmB(armB)) - (armA - startArmA(armA));
    }
};

// Обе ли части касания — бруски.
bool isBetweenBoxes(const Contact& contact, const std::vector<Body>& bodies);

// Касание тех же брусков там, где тела стоят сейчас: плечи — в нынешних осях, импульсы — от прежнего касания contact.
Contact findContactNow(const Contact& contact, const std::vector<Body>& bodies, const PairTravel& travel);

// Приводит плечи и зазоры найденного касания к началу кадра: так их держит запись кадра.
void returnToFrameStart(Contact& contact, const PairTravel& travel);

} // namespace kp
