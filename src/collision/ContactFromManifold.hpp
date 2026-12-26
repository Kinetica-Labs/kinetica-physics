#pragma once
// Переводит площадку, найденную общим поиском касаний (ContactManifold), в запись касания (Contact).

#include "collision/ContactPair.hpp"
#include "collision/narrowphase/Contact.hpp"

namespace kp {

// Записывает в contact нормаль, не больше четырёх точек площадки (ReducePatch.hpp) и плечи до центров масс.
// previous — касание этой пары в прошлом кадре или nullptr.
void fillFromManifold(Contact& contact, const ContactPair& pair, const std::vector<Body>& bodies,
                      const Contact* previous);

} // namespace kp
