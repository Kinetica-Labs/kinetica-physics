#pragma once
// Площадка касания, как её решают проходы по касаниям (sequential_impulse/): точки с массами, нормаль и две
// касательные, массы трения, кручения и качения, накопленные импульсы. T — float у поштучного решателя
// (ScalarContactSolver) и FloatLane8 у решателя по восемь площадок (WideContactSolver): та же запись, но в
// каждом числе по полосе на площадку.

#include "body/BodyState.hpp"
#include "collision/narrowphase/Contact.hpp"
#include "collision/BodyPath.hpp"

#include <array>

namespace kp {

// Точка площадки: вход от поиска касаний плюс массы из prepareMasses.
template<class T> struct ConstraintPoint : PointInput<T> {
    T normalMass{};         // кг: 1 / (mA⁻¹ + mB⁻¹ + (rA × n)·IA⁻¹(rA × n) + (rB × n)·IB⁻¹(rB × n))
    T distanceFromCenter{}; // м: расстояние до центра площадки, плечо момента кручения
};

// Всё, что за подшаги кадра не меняется: массы, направления, плечи.
template<class T> struct Patch {
    LaneVector<T> normal, tangent1, tangent2;               // оси мира; нормаль идёт от тела a к телу b
    Symmetric<T> inverseInertiaA, inverseInertiaB;          // в осях мира, 1/(кг·м²)
    T inverseMassA{}, inverseMassB{};                       // 1/кг
    T friction{};                                           // коэффициент трения μ
    LaneVector<T> centerArmA, centerArmB;                   // плечи центра площадки, где действует трение, м
    Symmetric<T> frictionMass; // обратная к отклику K на трение; порядок строк — t1, t2, кручение вокруг n
    T slidingMass{};           // кг: 1 / наибольший отклик вдоль площадки
    T twistMass{};             // кг·м²: 1 / отклик на кручение; ноль у площадки из одной точки
    Symmetric<T> rollingMass; // (IA⁻¹ + IB⁻¹)⁻¹, кг·м²; считается, только если есть сопротивление качению
    std::array<ConstraintPoint<T>, 4> points{};
};

// Импульсы, с которых начинается следующий подшаг и кадр; после кадра они уходят обратно в касание.
template<class T> struct ContactImpulses {
    std::array<T, 4> normal{}; // по точкам, Н·с
    T tangent1{}, tangent2{};  // вдоль касательных площадки, Н·с
    T twist{};                 // момент вокруг нормали, Н·м·с
    LaneVector<T> rolling;     // момент сопротивления качению, Н·м·с

    // Все импульсы, умноженные на одну долю: так страховка энергии (EnergyGuard) уменьшает импульсы острова.
    void scale(T share) {
        for (T& impulse : normal) impulse *= share;
        tangent1 *= share;
        tangent2 *= share;
        twist *= share;
        rolling = share * rolling;
    }
};

// м: пара, ушедшая дальше от места, где найдена её площадка, получает новую (ContactNow.hpp).
constexpr float kMostDrift = float(kLinearSlop);

// Площадка, решаемая поштучно, и откуда она взята.
struct ScalarContactConstraint {
    Patch<float> patch;
    ContactImpulses<float> impulses;
    int a{}, b{}; // номера тел
    int pointCount{};
    int contactIndex{}; // место касания в ContactList::contacts, куда уйдут импульсы
    float drift{};      // м: путь пары с тех пор, как найдена площадка (driftOf)
};

} // namespace kp
