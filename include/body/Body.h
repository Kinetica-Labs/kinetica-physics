#pragma once
// Твёрдое тело. Состояние — поза и импульсы, а не поза и скорости.
//
// Импульс p и момент импульса L — это то, что сохраняется: без внешних сил они не меняются
// вовсе, и в таком представлении не меняются побитово. Скорости выводятся из них:
//   v = p / m,   ω = R I⁻¹ Rᵀ L.
// Угловая скорость свободного тела сама меняется вместе с ориентацией — гироскопическая
// прецессия получается из формулы, отдельного гироскопического члена нет.
//
// Оси тела — главные оси инерции, начало — центр масс, поэтому тензор инерции диагонален.
//
// Невыпуклое тело — составное: несколько выпуклых частей, жёстко скреплённых в одно тело
// (CompoundBodyBuilder). Динамика у него одна, а контакт ищется для каждой части отдельно: часть
// выдаётся как тело с той же динамикой и своей формой (Body::part), и всё, что умеет работать с
// выпуклым телом, работает с частью без изменений.

#include <collision/shapes/Capsule.h>
#include <collision/shapes/Cylinder.h>
#include <collision/shapes/Sphere.h>
#include <body/MotionState.h>
#include <math/Matrix3x3.h>
#include <collision/shapes/ConvexHull.h>
#include <collision/broadphase/DynamicTree.h>
#include <math/Transform.h>

#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

namespace kp {

// Кто с кем не сталкивается: тела a и b не касаются, если в a.ignores есть бит из b.marks или в b.ignores — из a.marks,
// а также если у них одна группа group > 0 (звенья одного робота). Нули — тело касается всего. Как b3Filter у Box3D
// (categoryBits, maskBits, groupIndex), но маска записана исключением: так нули по умолчанию и значат «касается всего»,
// и ни один бит не уходит на это умолчание.
struct CollisionFilter {
    std::uint64_t marks = 0, ignores = 0;
    int group = 0;
};

inline bool touches(const CollisionFilter& a, const CollisionFilter& b) {
    return !(a.ignores & b.marks) && !(b.ignores & a.marks) && !(a.group > 0 && a.group == b.group);
}

// Тело: состояние движения (MotionState) и всё, что нужно для контакта, — форма, части, трение.
struct Body : MotionState {
    // Часть составного тела: выпуклая форма и её поза в осях тела.
    struct Part {
        std::shared_ptr<const ConvexShape> shape;
        Transform placement;
    };

    std::shared_ptr<const ConvexShape> shape; // в осях тела; без формы тело ни с чем не сталкивается
    // Поза формы в осях тела, если форма стоит не в них (placed): так выглядит часть составного
    // тела. У простого тела форма стоит в осях тела.
    Transform placement;
    bool placed = false;
    // Части составного тела; пусто — тело из одной формы. У составного тела shape — охватывающий
    // шар с центром в центре масс: всё, что рассуждает о теле целиком (дерево брусков, границы
    // скоростей), видит его, а контакт ищется по частям.
    std::shared_ptr<const std::vector<Part>> parts;
    // Дерево брусков частей в осях тела — у составного тела, в котором частей много: пол из
    // тысяч треугольников иначе пришлось бы перебирать подряд для каждого соседа.
    std::shared_ptr<const DynamicTree> partTree;
    Real friction = Real(0.5);    // коэффициент трения Кулона
    Real restitution = 0;         // коэффициент восстановления: 0 — неупругий удар, 1 — упругий
    CollisionFilter filter;       // с кем тело не сталкивается и кого не видит его луч (castRay)
    // Сопротивление среды, 1/с: скорость убывает как v' = −c v — поступательная с linearDamping,
    // угловая с angularDamping. Ноль — движение без потерь. За шаг h: v ← v / (1 + h c), как в
    // ReactPhysics3D и Box3D (у Bullet (1 − c)^h — то же в первом порядке). Затухание исчезает вместе
    // со скоростью и покоя не создаёт: тело в неустойчивом равновесии всё равно упадёт.
    Real linearDamping = 0;
    Real angularDamping = 0;
    // Внешние сила в центре масс, Н, и момент, Н·м, в мировых осях: действуют постоянными весь следующий
    // шаг мира и после него обнуляются, как в ReactPhysics3D, Jolt и Box3D. Тому, кто держит силу
    // постоянно, — прикладывать её перед каждым шагом (applyForce, applyTorque).
    Vector3 force;
    Vector3 torque;

    // Однородный брусок с полуразмерами halfExtents. Нулевая плотность — неподвижное тело.
    static Body box(Vector3 halfExtents, Real density, Vector3 position = {}) {
        Body body;
        body.position = position;
        body.mass = MassProperties::box(halfExtents, density);
        body.shape = std::make_shared<ConvexHull>(ConvexHull::box(halfExtents));
        return body;
    }
    // Однородный шар.
    static Body sphere(Real radius, Real density, Vector3 position = {}) {
        Body body;
        body.position = position;
        body.mass = MassProperties::sphere(radius, density);
        body.shape = std::make_shared<Sphere>(radius);
        return body;
    }

    // Однородная капсула вдоль своей оси Y: halfLength — половина длины прямой части.
    static Body capsule(Real halfLength, Real radius, Real density, Vector3 position = {}) {
        Body body;
        body.position = position;
        body.mass = MassProperties::capsule(halfLength, radius, density);
        body.shape = std::make_shared<Capsule>(halfLength, radius);
        return body;
    }

    // Однородный цилиндр вдоль своей оси Y; rounding — радиус скругления рёбер (Cylinder).
    static Body cylinder(Real halfHeight, Real radius, Real density, Vector3 position = {}, Real rounding = 0) {
        Body body;
        body.position = position;
        body.mass = MassProperties::cylinder(halfHeight, radius, density);
        body.shape = std::make_shared<Cylinder>(halfHeight, radius, rounding);
        return body;
    }

    // Однородное тело в форме выпуклой оболочки облака точек (body/MassFrame.h). Точки заданы в любых
    // удобных осях; position — куда поставить начало этих осей. Центр масс и главные оси инерции
    // находятся сами, поэтому position тела и его orientation после создания — не position и не
    // единичный поворот: это центр масс и главные оси в мире.
    static Body hull(const std::vector<Vector3>& points, Real density, Vector3 position = {});

    int partCount() const { return parts ? int(parts->size()) : 1; }
    // Часть как тело: динамика та же, форма и её поза — части. У простого тела — оно само.
    Body part(int index) const {
        if (!parts) return *this;
        Body piece = *this;
        piece.shape = (*parts)[size_t(index)].shape, piece.placement = (*parts)[size_t(index)].placement, piece.placed = true;
        piece.parts = nullptr;
        return piece;
    }

    // Поза формы в мире: у простого тела она же — оси тела.
    Transform pose() const {
        if (!placed) return {position, orientation};
        return {position + orientation.rotate(placement.position), orientation * placement.orientation};
    }
    // Радиус шара с центром в центре масс, охватывающего форму; у тела без формы — ноль.
    Real boundingRadius() const { return shape ? (placed ? placement.position.length() : Real(0)) + shape->boundingRadius() : Real(0); }

};

// Оси тела в мире: начало — центр масс.
inline Transform frameOf(const Body& body) { return {body.position, body.orientation}; }
// Скорость точки тела, заданной в мире: v + ω × r.
inline Vector3 pointVelocity(const Body& body, Vector3 point) { return body.linearVelocity() + body.angularVelocity().cross(point - body.position); }
// Импульс J, приложенный в точке мира: p += J, L += r × J.
inline void applyImpulse(Body& body, Vector3 impulse, Vector3 point) {
    if (body.isStatic()) return;
    body.linearMomentum += impulse;
    body.angularMomentum += (point - body.position).cross(impulse);
}
// Сила F в точке мира на следующий шаг: к силе в центре масс прибавляется F, к моменту — r × F. Плечо r
// берётся по нынешней позе и за шаг не меняется.
inline void applyForce(Body& body, Vector3 force, Vector3 point) {
    body.force += force;
    body.torque += (point - body.position).cross(force);
}
inline void applyTorque(Body& body, Vector3 torque) { body.torque += torque; }
// Приложена ли к телу внешняя сила или момент.
inline bool isForced(const Body& body) {
    return body.force.x != 0 || body.force.y != 0 || body.force.z != 0 || body.torque.x != 0 || body.torque.y != 0 || body.torque.z != 0;
}
// Кинетическая энергия: p²/2m + ½ L·ω.
inline Real kineticEnergyOf(const Body& body) { return 0.5 * body.mass.inverseMass * body.linearMomentum.dot(body.linearMomentum) + 0.5 * body.angularMomentum.dot(body.angularVelocity()); }

} // namespace kp
