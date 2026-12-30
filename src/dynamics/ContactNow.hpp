#pragma once
// Касание посреди кадра: площадка, найденная заново там, где тела стоят сейчас.
//
// Поиск касаний (ContactSearch) видит позы начала кадра. Куб, который кувыркается в падающей куче, за кадр
// поворачивается на 15–25°, и плоскость, взятая в начале, стоит уже поперёк его грани: решатель видит зазор там, где
// тела вошли друг в друга на сантиметры. Поэтому ушедшая пара получает новую площадку. Подшаг при этом прежний.
//
// Запись касания в кадре держит плечи и зазоры начала кадра, поэтому найденная площадка приводится к нему.

#include "body/BodyState.hpp"
#include "collision/narrowphase/Contact.hpp"
#include "dynamics/sequential_impulse/ContactList.hpp"

#include <optional>
#include <vector>

namespace kp {

// Что пара тел прошла с начала кадра.
struct PairTravel {
    Quaternion turnA, turnB;
    Vector3 shift; // м: сдвиг центра масс B относительно A

    PairTravel(const BodyState& a, const BodyState& b)
        : turnA(turnOf(a)), turnB(turnOf(b)), shift(toReal(b.deltaPosition - a.deltaPosition)) {}
    Vector3 startArmA(Vector3 arm) const { return turnA.rotateInverse(arm); }
    Vector3 startArmB(Vector3 arm) const { return turnB.rotateInverse(arm); }
    // Сдвиг точки B относительно точки A с начала кадра, м; плечи — нынешние, точки закреплены на телах.
    Vector3 pointShift(Vector3 armA, Vector3 armB) const {
        return shift + (armB - startArmB(armB)) - (armA - startArmA(armA));
    }
};

// Касание тех же частей там, где тела стоят сейчас: плечи — в нынешних осях, импульсы — от прежнего касания contact.
// Ответа нет, и верно прежнее касание, в двух случаях:
//   — часть закрыта соседками: рельеф и многогранники составных тел ведёт только поиск начала кадра;
//   — части сейчас далеко. Касание выбрасывать нельзя: быстрые тела встретятся до следующего поиска, и остановит их
//     только оно. Шары навстречу по 60 м/с сближаются за подшаг на 25 см.
std::optional<Contact> findContactNow(const ContactList& list, const Contact& contact, const std::vector<Body>& bodies,
                                      const PairTravel& travel);
// Приводит плечи и зазоры найденного касания к началу кадра.
void returnToFrameStart(Contact& contact, const PairTravel& travel);

// Меняет касание index на найденное заново. false — касание прежнее: ответа нет (findContactNow),
// тело летит с мнимого места (BodySolverData::startsElsewhere) или это встреча вписанных шаров
// (PairTouch::fillBallContact), которая лежит сразу за настоящим касанием той же пары.
bool renewContact(ContactList& list, size_t index, const std::vector<Body>& bodies,
                  const StepArray<BodyState>& states);

} // namespace kp
