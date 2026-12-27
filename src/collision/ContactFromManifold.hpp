#pragma once
// Переводит площадку, найденную общим поиском касаний (ContactManifold), в запись касания (Contact).

#include "collision/ContactPair.hpp"
#include "collision/narrowphase/Contact.hpp"

namespace kp {

// Записывает в contact нормаль, не больше четырёх точек площадки (ReducePatch.hpp) и плечи до центров масс.
// a и b — тела пары; previous — касание этой пары в прошлом кадре или nullptr.
void fillFromManifold(Contact& contact, const ContactPair& pair, const Body& a, const Body& b, const Contact* previous);

} // namespace kp
