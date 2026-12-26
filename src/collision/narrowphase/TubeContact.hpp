#pragma once
// Контакт по линии: две трубки, лежащие вдоль друг друга. Ребро многогранника — трубка нулевого радиуса.

#include "collision/narrowphase/ContactManifold.hpp"
#include "collision/shapes/Tube.hpp"

namespace kp {

struct TubeContact {
    // Контакт single из одной точки — ближайших точек пары — и концы общего участка трубок a и b с зазором до
    // margin [м], номера точек — firstId и следующий. Если касаются (зазор до touching [м]) оба конца,
    // площадку задают они: ближайшая точка между ними случайна. Общего участка нет — ответ single.
    static ContactManifold along(const ContactManifold& single, const Tube& a, const Tube& b, Real margin,
                                 Real touching, std::uint32_t firstId);
};

} // namespace kp
