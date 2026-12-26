#pragma once
// Кто кого коснулся и кто разошёлся за шаг — для EventListener. Смотрит на шаг снаружи и ничего в нём не меняет. Пока
// мир никто не слушает, он не работает.
//
// Пара касается, если в этом шаге она ударилась или давит в конце. Начавшись, касание держится, пока зазор не вырастет
// до kPartedGap: иначе дрожание в микрометры превращало бы одно касание в сотню.
//
// Удар бывает и внутри шага: прыгучий мяч к концу кадра уже улетел. Точный шаг называет свои удары сам (addStrikes). У
// основного удар виден по движению: при скоростях начала кадра пара встретилась бы до его конца, а в конце она больше
// не сближается.

#include "collision/ContactPair.hpp"
#include "dynamics/ContactForces.hpp"
#include "world/World.hpp"

#include <vector>

namespace kp {

class TouchTracker {
public:
    struct Changes {
        std::vector<Touch> began, ended;
    };

    void startStep(const World& world);
    // Точки, на которые в точном шаге пришёлся удар; before — тела перед ним.
    void addStrikes(const std::vector<ContactPair>& pairs, const ContactForces& struck,
                    const std::vector<Body>& before);
    // Точка касания в конце шага; удобнее всего — по возрастанию пар.
    void addPoint(const TouchingPoint& point, const World& world, Real dt);
    // Что изменилось с прошлого шага.
    Changes finishStep(const World& world);

private:
    struct Motion { // тело в начале шага
        BodyId id;
        Vector3 position, velocity, spin;
        bool falls = false; // тяжесть его разгоняет
        Vector3 velocityAt(Vector3 point) const { return velocity + spin.cross(point - position); }
    };
    bool wasTouching(const Touch& pair);
    void mergeByPair();

    std::vector<Motion> m_start; // по телам
    std::vector<Touch> m_now;    // этого шага; к концу — по одному на пару, по возрастанию номеров
    std::vector<Touch> m_last;   // прошлого
    size_t m_cursor = 0;         // место в m_last, где нашлась прошлая пара: следующая обычно рядом
};

} // namespace kp
