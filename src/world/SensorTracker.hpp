#pragma once
// Кто вошёл в датчики и кто из них вышел за шаг — для EventListener. Датчик — тело с filter.isSensor; обычно без массы:
// оно стоит или едет с заданной скоростью (Body::drivenVelocity). Замечает подвижные тела, спящие тоже; пол и стены —
// нет. Спросить, кто внутри прямо сейчас, можно и без слушателя: overlapShape (collision/SceneQuery.hpp).
//
// Смотрит на позы конца шага: тело, пролетевшее тонкий датчик насквозь за один шаг, он не заметит. Пока мир никто не
// слушает, не работает; цена шага — число датчиков на число тел.

#include "world/World.hpp"

#include <utility>
#include <vector>

namespace kp {

class SensorTracker {
public:
    using Visit = std::pair<BodyId, BodyId>; // датчик, посетитель
    struct Changes {
        std::vector<Visit> entered, left;
    };
    // Что изменилось с прошлого шага.
    Changes finishStep(const World& world);

private:
    std::vector<Visit> m_last; // по возрастанию мест датчика и посетителя
};

} // namespace kp
