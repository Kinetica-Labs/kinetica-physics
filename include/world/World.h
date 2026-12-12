#pragma once
// Мир твёрдых тел. Шаг читается как оглавление: по строке на стадию.

#include <joints/BallAndSocketJoint.h>
#include <joints/CardanJoint.h>
#include <joints/CylindricalJoint.h>
#include <joints/FixedJoint.h>
#include <joints/GearJoint.h>
#include <joints/DistanceJoint.h>
#include <joints/RackAndPinionJoint.h>
#include <joints/HingeJoint.h>
#include <joints/JointSet.h>
#include <joints/PathJoint.h>
#include <joints/SliderJoint.h>
#include <joints/TetherJoint.h>
#include <collision/CandidateMemory.h>
#include <collision/ContactPair.h>
#include <collision/ManifoldMemory.h>
#include <collision/RayCast.h>
#include <body/Body.h>
#include <world/IslandSleep.h>
#include <dynamics/event_driven/ContactSolver.h>
#include <dynamics/event_driven/ExactStep.h>
#include <dynamics/time_stepping/SoftStep.h>
#include <dynamics/box_step/BoxStep.h>

#include <vector>

namespace kp {

enum class BodyId : int {};

// Прибор снаружи шага: таймер, учёт энергии, отрисовка. Физика о приборах не знает.
class World;
class StepObserver {
public:
    virtual ~StepObserver() = default;
    virtual void after(StepStage stage, const World& world) = 0;
    // Память тёплого старта после последнего решённого подшага. Касательная сила в мировых
    // осях действует на тело b. Для импульса всего кадра требуется учесть каждый подшаг и удар.
    static const ContactForces& cachedContactForces(const World& world);
    // Список с начала последнего обновления быстрого шага, в момент StepStage::Pairs.
    static const std::vector<ContactPair>& contactPairs(const World& world);
    static const BoxStep& boxStep(const World& world);
};

class World {
public:
    Vector3 gravity{0, Real(-9.81), 0}; // м/с²
    StepObserver* observer = nullptr;
    // Проход по опорам исправляет остаточное сближение свыше геометрического допуска.
    // Две подвижные стороны получают равные противоположные импульсы в точке контакта.
    static constexpr bool kDefaultShockPropagation = true;
    bool shockPropagation = kDefaultShockPropagation;
    // Наибольшее число отрезков в одном шаге; ноль — без предела. Шаг, которому отрезков не
    // хватило, кончается раньше dt (Report::unfinished): мир в нём отстаёт от часов, зато окно
    // с живой сценой не замирает на шаге с сотней событий.
    int maxSegments = 0;
    // Шаг с постоянной ценой кадра (dynamics/time_stepping/SoftStep.h): подшаги и проходы по контактам, как в
    // Box3D; настройки — soft. Приближённый; без этого флага шаг точный и служит эталоном.
    bool realtime = false;
    // Быстрый шаг «как Box3D» (dynamics/box_step/): float, 8 площадок одной командой, точность Box3D — стопки
    // не держит, 11 из 21 стандартной сцены не проходит (2026-12-12). Без флага быстрый шаг точный (SoftStep).
    // Что выбрано по умолчанию, задаёт сборка: cmake -DKP_FAST_STEP=ON — «быстро», без него — «точно».
#ifdef KP_FAST_STEP
    static constexpr bool kDefaultBox3d = true;
#else
    static constexpr bool kDefaultBox3d = false;
#endif
    bool box3d = kDefaultBox3d;
    SoftStep soft;

    // Сон островов. Остров — тела, связанные касанием или сочленением. Если все тела острова
    // медленнее sleepSpeed дольше sleepTime, остров засыпает: его тела на время сна становятся
    // неподвижными (масса убирается, импульсы обнуляются) и не стоят шагу ничего. Остров
    // просыпается целиком, когда к нему может прикоснуться бодрствующее тело, когда его телу дали
    // импульс или приложили силу, когда включили привод его сочленения или изменили силу тяжести. Сон выключен по
    // умолчанию: он останавливает тело, которое двигалось, пусть и медленнее порога, — это
    // допуск, а не точность. Скорость тела — скорость его самой быстрой точки: |v| + |ω| R.
    // Неподвижное тело, которое передвинули из-под спящих, их не будит: разбудить нужно самому.
    bool sleeping = false;
    Real sleepSpeed = Real(1e-4); // м/с
    Real sleepTime = Real(0.5);   // с
    bool asleep(BodyId id) const { return sleep_.asleep(size_t(id)); }
    void wake(BodyId id) { sleep_.wake(bodies_, size_t(id)); }
    // Масса тела; у спящего — та, что вернётся к нему при пробуждении.
    const MassProperties& mass(BodyId id) const { return asleep(id) ? sleep_.mass(size_t(id)) : bodies_[size_t(id)].mass; }

    BodyId addBody(const Body& body) {
        bodies_.push_back(body);
        return BodyId(int(bodies_.size()) - 1);
    }
    // Сочленение двух тел (joints/): вид — класс-наследник Joint, прочие аргументы — как у его
    // конструктора после тел. Сочленённые тела друг с другом не сталкиваются: у них общая точка,
    // и их формы там обычно перекрыты. Возвращённая ссылка живёт, пока жив мир.
    template <class Kind, class... Rest> Kind& addJoint(BodyId a, BodyId b, Rest&&... rest) {
        return joints_.add(Kind(int(a), body(a), int(b), body(b), std::forward<Rest>(rest)...));
    }
    const JointSet& joints() const { return joints_; }
    // Сочленение по порядку добавления, как его вид: world.joint<SliderJoint>(0).
    template <class Kind> Kind& joint(size_t index) { return dynamic_cast<Kind&>(joints_[index]); }

    Body& body(BodyId id) { return bodies_[size_t(id)]; }
    const Body& body(BodyId id) const { return bodies_[size_t(id)]; }
    const std::vector<Body>& bodies() const { return bodies_; }

    // Продвигает мир на dt: шагом с постоянной ценой кадра (realtime) или точным (ExactStep).
    void step(Real dt);

    // Что произошло за последний шаг.
    struct Report : ExactStep::Report {
        int asleep = 0; // сколько тел спит после шага
    };
    const Report& report() const { return report_; }
private:
    friend const ContactForces& StepObserver::cachedContactForces(const World&);
    friend const std::vector<ContactPair>& StepObserver::contactPairs(const World&);
    friend const BoxStep& StepObserver::boxStep(const World&);
    bool quiet(Real dt) const;
    void selectStepMemory();
    std::vector<Body> bodies_;
    JointSet joints_;
    BoxStep boxStep_;
    ContactForces contactForces_; // силы в точках контакта с прошлого отрезка — для тёплого старта
    ManifoldMemory manifolds_;    // площадки пар с прошлого обновления быстрого шага
    mutable std::vector<ContactPair> pairs_; // пары обновления быстрого шага: память под них держится между обновлениями
    CandidateMemory candidates_;     // кандидаты в пары с прошлого поиска: в покое дерево брусков заново не строится
    std::vector<std::vector<Real>> jointImpulses_; // импульсы связей сочленений с прошлого кадра (SoftStep)
    Report report_;
    // Пара, остановкой скольжения которой закончился прошлый отрезок: на следующем она не скользит.
    ContactSolver::SlidingStop stopped_;
    IslandSleep sleep_;
};

inline const ContactForces& StepObserver::cachedContactForces(const World& world) { return world.contactForces_; }
inline const std::vector<ContactPair>& StepObserver::contactPairs(const World& world) {
    world.boxStep_.observe(world.pairs_);
    return world.pairs_;
}
inline const BoxStep& StepObserver::boxStep(const World& world) { return world.boxStep_; }

// Сочленения по общей точке и оси в мире, при нынешних позах тел; упругая привязь точки pointA тела a
// к точке pointB тела b (точки — в мире). Удобства поверх World::addJoint.
inline BallAndSocketJoint& addBallJoint(World& world, BodyId a, BodyId b, Vector3 anchor) { return world.addJoint<BallAndSocketJoint>(a, b, anchor); }
inline HingeJoint& addHinge(World& world, BodyId a, BodyId b, Vector3 anchor, Vector3 axis) { return world.addJoint<HingeJoint>(a, b, anchor, axis); }
inline GearJoint& addGear(World& world, BodyId a, BodyId b, Vector3 shaft, int teethA, int teethB) { return world.addJoint<GearJoint>(a, b, shaft, teethA, teethB); }
inline DistanceJoint& addDistance(World& world, BodyId a, Vector3 pointA, BodyId b, Vector3 pointB) {
    return world.addJoint<DistanceJoint>(a, b, pointA, pointB);
}
inline RackAndPinionJoint& addRackAndPinion(World& world, BodyId rack, BodyId pinion, Vector3 pivot,
                                          Vector3 shaft, Vector3 travel, Real pitchRadius) {
    return world.addJoint<RackAndPinionJoint>(rack, pinion, pivot, shaft, travel, pitchRadius);
}
inline SliderJoint& addSlider(World& world, BodyId a, BodyId b, Vector3 anchor, Vector3 axis) { return world.addJoint<SliderJoint>(a, b, anchor, axis); }
// Точка anchor тела b идёт по кривой через точки through, закреплённой в теле a (PathJoint).
inline PathJoint& addPathJoint(World& world, BodyId a, BodyId b, Vector3 anchor, const std::vector<Vector3>& through, bool closed = false) {
    return world.addJoint<PathJoint>(a, b, anchor, through, closed);
}
inline FixedJoint& addWeld(World& world, BodyId a, BodyId b, Vector3 anchor) { return world.addJoint<FixedJoint>(a, b, anchor); }
inline CardanJoint& addCardan(World& world, BodyId a, BodyId b, Vector3 anchor, Vector3 axis, Vector3 cross) { return world.addJoint<CardanJoint>(a, b, anchor, axis, cross); }
inline TetherJoint& addTether(World& world, BodyId a, Vector3 pointA, BodyId b, Vector3 pointB, Real stiffness, Real damping) {
    return world.addJoint<TetherJoint>(a, b, pointA, pointB, stiffness, damping);
}
// Первое тело на пути луча (collision/RayCast.h).
inline RayHit castRay(const World& world, const Ray& ray) { return castRay(world.bodies(), ray); }
// Координата шарнира (рад) или ползуна (м).
inline Real coordinate(const World& world, const SingleFreedomJoint& joint) { return joint.coordinate(world.bodies()); }

} // namespace kp
