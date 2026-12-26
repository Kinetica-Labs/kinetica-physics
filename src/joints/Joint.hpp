#pragma once
// Сочленение: связь двух тел, запирающая часть из шести свобод их относительного движения —
// трёх перемещений и трёх поворотов. Все привычные сочленения — один и тот же набор запертых
// свобод с разными значениями:
//
//   сочленение            заперто перемещений   заперто поворотов   остаётся свобод
//   шаровое  (ball)       3                     0                   3 поворота
//   шарнир   (hinge)      3                     2                   поворот вокруг оси
//   карданное (cardan)    3                     1                   два поворота: вокруг оси y
//                                                                   тела a и вокруг оси z тела b;
//                                                                   кручение вала передаётся
//   ползун   (slider)     2                     3                   перемещение вдоль оси
//   цилиндрическое        2                     2                   поворот и перемещение по оси
//   жёсткое  (weld)       3                     3                   ни одной
//   упругая сварка        3                     0, упруго держит 3  изгиб и кручение (ElasticWeldJoint)
//   по траектории (path)  2 поперёк кривой      0 или 3             перемещение вдоль кривой (PathJoint)
//
// У каждого тела своя точка сочленения и свои оси, заданные в осях тела; ось x — главная: ось
// шарнира, направление ползуна. Запертая свобода — линия связи (Bond): скорость вдоль неё обязана
// быть нулевой. Перемещение запирается в точке сочленения тела b: импульс связи приложен к обоим
// телам в одной и той же точке с противоположным знаком, поэтому суммарные импульс и момент
// импульса пары не меняются вовсе. Линии связи решаются той же
// точной системой, что и контакты (ContactSolver): для неё связь — равенство, контакт —
// неравенство.
//
// Неподвижная опора — обычное тело с нулевой плотностью.
//
// Каждый вид сочленения — свой класс-наследник: он говорит, какие связи из общего набора ему
// нужны (build). Решатели про виды не знают и спрашивают только связи (bonds).

#include "body/Body.hpp"
#include "joints/Bond.hpp"

#include <memory>
#include <optional>
#include <vector>

namespace kp {

class SingleFreedomJoint;

// Повороты, запертые сочленением, у которого заперта точка: никакие, поперёк главной оси или все.
enum class TurnLock { none, acrossAxis, all };

// Что держит сочленение без привода и пределов, у которого заперта не точка с поворотами: ось тела b на оси тела a
// (цилиндрическое), точку с осями крестовины (карданное), точку с пределом наклона (шаровое с конусом) или расстояние
// между точками (тяга); точку, а повороты — упруго (упругая сварка);
// привязь не держит ничего, а тянет.
enum class LineLock { axis, cross, cone, length, elastic, pull };

// Расстояние до ближайшего предела хода и сторона, с которой он лежит.
struct LimitGap {
    Real gap, side; // side = +1 — нижний предел, −1 — верхний
};

class Joint {
public:
    int a = 0, b = 0;          // номера тел
    Vector3 anchorA, anchorB;  // точка сочленения в осях каждого тела
    Quaternion frameA, frameB; // оси сочленения в осях каждого тела; x — главная ось

    virtual ~Joint() = default;

    // Связи при нынешних позах тел bodies; уход связей считается по скоростям тел moving. У
    // сочленения двух неподвижных (или спящих) тел связей нет: двигать ими некого.
    std::vector<Bond> bonds(const std::vector<Body>& bodies, const std::vector<Body>& moving) const;
    // Перезаписывает result, сохраняя его запас для следующего сочленения.
    void writeBonds(const std::vector<Body>& bodies, const std::vector<Body>& moving, std::vector<Bond>& result) const;

    // Тела сочленения сталкиваются друг с другом. Обычно нет: они соединены вплотную.
    virtual bool collides() const { return false; }
    // Сочленение само двигает тела: привод или натянутая привязь. Такое не даёт острову уснуть.
    virtual bool pushes() const { return false; }
    // Связи есть: отпущенная привязь ничего не держит.
    virtual bool holds() const { return true; }
    // Перед шагом мира длиной dt, с: привод положения выбирает скорость.
    virtual void prepareStep(const std::vector<Body>&, Real) {}
    // Постоянная сила привода за время h.
    virtual void applyDrive(std::vector<Body>&, Real) const {}
    // Сочленение с одной управляемой свободой — шарнир или ползун; у прочих nullptr.
    virtual const SingleFreedomJoint* singleFreedom() const { return nullptr; }
    // Заперта точка и часть поворотов, и больше ничего: такие сочленения шаг как Box3D решает своим ядром.
    virtual std::optional<TurnLock> pointLock() const { return std::nullopt; }
    virtual std::optional<LineLock> lineLock() const { return std::nullopt; }
    // Сколько осталось до предела хода; без предела — ничего.
    virtual std::optional<LimitGap> limit(const Body&, const Body&) const { return std::nullopt; }

protected:
    Joint() = default;
    // anchor и axis — точка и главная ось сочленения в мире при нынешних позах тел.
    Joint(int a, const Body& bodyA, int b, const Body& bodyB, Vector3 anchor, Vector3 axis = {1, 0, 0});

    // Движение пары в точке сочленения: всё, из чего собираются связи.
    struct Motion {
        const Body *bodyA, *bodyB;        // тела в позах, для которых собираются связи
        Quaternion frameA, frameB;        // оси сочленения в мире
        Vector3 wa, wb, spinUpA, spinUpB; // угловые скорости и ускорения тел без сил
        Vector3 pa, pb, armA, armB;       // точки сочленения и плечи до точки тела b
        Vector3 pointA, pointB, apart;    // скорости тел в этой точке и ускорение расхождения
    };
    virtual void build(const Motion& motion, std::vector<Bond>& bonds) const = 0;

    // Общий набор связей, из которого наследники берут нужные.
    Bond travelLine(const Motion& motion, int axis) const; // перемещение вдоль оси сочленения
    // то же вдоль единичного направления, которое несёт тело a
    Bond travelLine(const Motion& motion, Vector3 along) const;
    Bond turnLine(const Motion& motion, int axis) const; // поворот вокруг оси сочленения
    void lockTravel(const Motion& motion, int axis, std::vector<Bond>& bonds) const;
    void lockAllTurns(const Motion& motion, std::vector<Bond>& bonds) const;
    // Скорость изменения произведения ofB × ofA, если направление ofA несёт тело a, а ofB — тело b.
    static Vector3 crossRate(const Motion& motion, Vector3 ofB, Vector3 ofA);
    // направление ofB, которое несёт тело b, остаётся перпендикулярным направлению ofA тела a
    Bond perpendicularLine(const Motion& motion, Vector3 ofA, Vector3 ofB) const;
    // свободен только поворот вокруг главной оси
    void lockTurnsAcrossAxis(const Motion& motion, std::vector<Bond>& bonds) const;
};

} // namespace kp
