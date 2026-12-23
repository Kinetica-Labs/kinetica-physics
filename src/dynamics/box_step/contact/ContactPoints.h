#pragma once
// Запись касания из найденной геометрии.

#include <collision/ContactPair.h>
#include <dynamics/box_step/Contact.h>

namespace kp::boxstep {

// Площадка общего поиска — не больше четырёх точек (ReducePatch.h); before — касание этой пары в прошлом кадре или nullptr.
void takePatch(Contact& contact, const ContactPair& pair, const std::vector<Body>& bodies, const Contact* before);

} // namespace kp::boxstep
