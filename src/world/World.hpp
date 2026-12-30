#pragma once
// Мир твёрдых тел: тела, сочленения и шаг времени.
//
//   World world;
//   world.method = StepMethod::Realtime;
//   world.addBody(Body::box({5, 0.5, 5}, 0, {0, -0.5, 0}));                         // пол: плотность 0 — неподвижен
//   const BodyId cube = world.addBody(Body::box({0.5, 0.5, 0.5}, 1000, {0, 3, 0})); // куб в 1 м, 1000 кг/м³
//   for (int frame = 0; frame < 120; ++frame) world.step(Real(1) / 60);
//   const Vector3 where = world.body(cube).position;
//
// Единицы — метры, килограммы, секунды, радианы; ось y смотрит вверх. Мир можно копировать: копия, снятая между
// шагами, идёт дальше бит в бит как оригинал.

#include "body/Body.hpp"
#include "collision/SceneQuery.hpp"
#include "dynamics/StepReport.hpp"
#include "dynamics/StepSettings.hpp"
#include "joints/JointReaction.hpp"
#include "joints/JointSet.hpp"
#include "memory/Indirect.hpp"
#include "world/StepObserver.hpp"

#include <cassert>
#include <cstdint>
#include <vector>

namespace kp {

// Номер тела в мире: его место в World::bodies(). Место удалённого тела достаётся новому, поэтому номер помнит и
// поколение места: старый номер не укажет на чужое тело (World::contains).
class BodyId {
public:
    constexpr BodyId() = default;
    constexpr explicit BodyId(int place, int generation = 0) : m_place(place), m_generation(generation) {}
    constexpr explicit operator int() const { return m_place; }
    constexpr explicit operator size_t() const { return size_t(m_place); }
    constexpr int generation() const { return m_generation; }
    constexpr bool operator==(BodyId other) const {
        return m_place == other.m_place && m_generation == other.m_generation;
    }
    constexpr bool operator!=(BodyId other) const { return !(*this == other); }

private:
    int m_place = 0, m_generation = 0;
};

// Чем мир шагает.
enum class StepMethod {
    Exact,    // точный, эталон: каждый удар решается в свой момент, и цена кадра растёт с числом событий
    Realtime  // основной: постоянная цена кадра — для окна, игр и роботов
};

// Сила в точке касания двух тел в конце шага: тело a давит на тело b силой normalForce · normal + friction.
struct PointForce {
    BodyId a, b;
    int partA = 0, partB = 0; // части составных тел
    std::uint32_t point = 0;  // номер точки: пока касание то же, он не меняется
    Vector3 position, normal; // в мире; нормаль — от a к b
    Real normalForce = 0;     // Н
    Vector3 friction;         // Н: трение касания поровну между его точками
};

class World;

// Тела коснулись. Нормаль — от a к b; если касаний у пары несколько, здесь самое быстрое.
struct Touch {
    BodyId a, b;
    Vector3 position, normal; // в мире
    Real speed = 0;           // м/с: с какой скоростью они сближались в этой точке
};

// Слушатель событий мира. Программа наследует его, переопределяет то, что ей интересно, и отдаёт миру:
//
//   class Sounds : public EventListener {
//       void onTouchBegin(World&, const Touch& touch) override { playSound(touch.position, touch.speed); }
//   };
//   Sounds sounds;
//   world.listener = &sounds;
//
// Мир зовёт его в конце step, когда всё уже посчитано: здесь можно толкать, добавлять и убирать тела.
class EventListener {
public:
    virtual ~EventListener() = default;
    // О каждом касании сообщается дважды: когда оно началось и когда кончилось. Тело к этому времени мог убрать
    // сам слушатель или программа, поэтому номер стоит проверить (World::contains).
    virtual void onTouchBegin(World&, const Touch&) {}
    virtual void onTouchEnd(World&, BodyId, BodyId) {}
    // Тело вошло в датчик (Body::filter, isSensor) и вышло из него.
    virtual void onSensorEnter(World&, BodyId /*sensor*/, BodyId /*visitor*/) {}
    virtual void onSensorLeave(World&, BodyId /*sensor*/, BodyId /*visitor*/) {}
};

class World {
public:
    World();

    Vector3 gravity{0, Real(-9.81), 0}; // м/с²
    StepMethod method = StepMethod::Exact;
    StepSettings settings;            // шага Realtime; у точного настроек нет
    StepObserver* observer = nullptr; // прибор, которому шаг сообщает о каждой своей стадии
    EventListener* listener = nullptr; // кому сообщать о событиях; никому — мир за ними и не следит

    // Точному шагу на один кадр — не больше стольких отрезков времени; ноль — без предела. Шаг, которому их не
    // хватило, кончается раньше dt (StepReport::unfinished): мир отстаёт от часов, зато окно не замирает.
    int maxSegments = 0;

    // Сон. Остров — тела, связанные касанием или сочленением. Когда все они дольше sleepTime медленнее sleepSpeed
    // (это скорость самой быстрой точки тела: |v| + |ω| R), остров засыпает и стоит, пока его не разбудят. Будят его
    // целиком: касание бодрствующего тела, импульс или сила, привод сочленения, новая сила тяжести. Самому будить
    // надо, когда у сочленения спящих сменили предел, пружину или место крепления, а в шаге Exact — ещё и
    // когда из-под спящего убрали опору.
    // По умолчанию сон выключен: он останавливает тело, которое двигалось, и это допуск, а не точность.
    bool sleeping = false;
    Real sleepSpeed = Real(1e-4); // м/с
    Real sleepTime = Real(0.5);   // с
    bool asleep(BodyId id) const;
    void wake(BodyId id);

    BodyId addBody(const Body& body);
    // Убирает тело вместе с его сочленениями и будит всех, кто его касался. Номера остальных тел прежние: на месте
    // удалённого остаётся тело без формы и массы, пока место не займёт новое. Ответ: было ли что убирать.
    bool removeBody(BodyId id);
    // Живо ли тело с этим номером.
    bool contains(BodyId id) const {
        return size_t(id) < m_bodies.size() && idAt(int(id)) == id && isTaken(id.generation());
    }
    // Номер тела, которое сейчас стоит на месте place, — например, того, в которое попал луч (CastHit::body).
    BodyId idAt(int place) const { return BodyId(place, m_generations[size_t(place)]); }

    Body& body(BodyId id) {
        assert(contains(id));
        return m_bodies[size_t(id)];
    }
    const Body& body(BodyId id) const {
        assert(contains(id));
        return m_bodies[size_t(id)];
    }
    const std::vector<Body>& bodies() const { return m_bodies; }
    const MassProperties& mass(BodyId id) const; // у спящего — та, что вернётся к нему при пробуждении

    // Сочленение двух тел: вид — класс из joints/, остальные аргументы — как у его конструктора после тел. Короче —
    // addHinge, addSlider и другие из world/WorldJoints.hpp. Сочленённые тела друг с другом не сталкиваются: у них
    // общая точка, и формы там обычно перекрыты. Возвращённая ссылка живёт, пока не убрали сочленение или его тело.
    template<class Kind, class... Rest> Kind& addJoint(BodyId a, BodyId b, Rest&&... rest) {
        return m_joints.add(Kind(int(a), body(a), int(b), body(b), std::forward<Rest>(rest)...));
    }
    // Убирает сочленение — то самое, что вернул addJoint, — и будит его тела. Номера сочленений, добавленных после
    // него, уменьшаются на один. Ответ: было ли оно в этом мире.
    bool removeJoint(const Joint& joint);
    // Сочленение по порядку добавления, как его вид: world.joint<SliderJoint>(0).
    template<class Kind> Kind& joint(size_t index) { return dynamic_cast<Kind&>(m_joints[index]); }
    const JointSet& joints() const { return m_joints; }

    // Продвигает мир на dt секунд шагом method.
    void step(Real dt);
    const StepReport& report() const { return m_report; }

private:
    struct Steps; // шаги мира и то, что они помнят между кадрами (src/world/WorldSteps.hpp)
    friend class StepObserver;
    friend JointReaction reaction(const World& world, size_t joint);
    friend std::vector<PointForce> contactForces(const World& world);

    static bool isTaken(int generation) { return generation % 2 == 0; }

    void advance(Real dt);
    void stepExact(Real dt);
    void stepRealtime(Real dt);
    void collectReactions(Real dt);
    void reportTouches(Real dt);
    void fallAsleep(Real dt);
    StageObserver stageObserver(); // сообщает прибору observer о каждой стадии; прибора нет — пустой

    std::vector<Body> m_bodies;
    // По местам тел: растёт на один, когда тело встаёт на место и когда его убирают. У занятого места чётное.
    std::vector<int> m_generations;
    std::vector<int> m_freePlaces; // последнее освобождённое займут первым
    JointSet m_joints;
    StepReport m_report;
    Indirect<Steps> m_steps;
};

// Что сочленение сделало со своим телом a за последний шаг. joint — номер по порядку добавления.
JointReaction reaction(const World& world, size_t joint);

// Точки, которые давят в конце последнего шага. Точки нет в списке — силы в ней нет. Мгновенные удары сюда не входят: у
// них есть импульс, но нет силы. Спящие тела в шаге Exact сил не показывают (World::asleep).
std::vector<PointForce> contactForces(const World& world);

// Первое тело на пути луча (collision/SceneQuery.hpp).
inline CastHit castRay(const World& world, const Ray& ray) { return castRay(world.bodies(), ray); }
// Докуда доедет форма, не поворачиваясь: castShape(world, Capsule(0.5, 0.3), {}, {position, direction, 2}).
inline CastHit castShape(const World& world, const ConvexShape& shape, Quaternion orientation, const Ray& path) {
    return castShape(world.bodies(), shape, orientation, path);
}
// Кто стоит в этой области: overlapShape(world, Sphere(2), {centre, {}}).
std::vector<BodyId> overlapShape(const World& world, const ConvexShape& shape, const Transform& pose);

} // namespace kp
