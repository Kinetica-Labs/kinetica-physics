#pragma once
// Твёрдое тело: где оно, как движется, какой формы и из чего сделано.
//
//   Body ball = Body::sphere(0.5, 1000, {0, 3, 0}); // радиус 0,5 м, плотность воды, центр на высоте 3 м
//   ball.restitution = 0.8;                         // прыгучий
//
// Тело помнит импульсы, а не скорости: без внешних сил импульсы не меняются, и вычислять тут нечего. Скорости из них
// следуют:  v = p / m,  ω = I⁻¹ L.

#include "body/CollisionFilter.hpp"
#include "body/MotionState.hpp"
#include "collision/DynamicTree.hpp"
#include "collision/shapes/Capsule.hpp"
#include "collision/shapes/ConvexHull.hpp"
#include "collision/shapes/Cylinder.hpp"
#include "collision/shapes/Sphere.hpp"
#include "math/Transform.hpp"

#include <memory>
#include <vector>

namespace kp {

struct Body : MotionState {
    std::shared_ptr<const ConvexShape> shape; // без формы тело ни с чем не сталкивается
    Real friction = Real(0.5);                // коэффициент трения Кулона
    Real restitution = 0;                     // отскок: 0 — удар неупругий, 1 — упругий
    CollisionFilter filter;                   // с кем тело не сталкивается

    // Сопротивление среды, 1/с: v′ = −c v. Ноль — движение без потерь.
    Real linearDamping = 0;
    Real angularDamping = 0;

    // Сопротивление воздуха, кг/м: сила airDrag · v² против движения. Ноль — воздуха нет.
    //   airDrag = ½ ρ C S:   ρ — плотность воздуха, 1,2 кг/м³;   S — площадь поперёк движения, м²;
    //   C — коэффициент формы: у шара около 0,47, у куба гранью вперёд около 1,05.
    // Кубик со стороной 10 см: ½ · 1,2 · 1,05 · 0,01 = 0,0063 кг/м.
    Real airDrag = 0;

    // Внешняя сила в центре масс, Н, и момент, Н·м, в осях мира. Действуют один шаг и обнуляются.
    Vector3 force;
    Vector3 torque;

    // Шаг Realtime поворачивает тело за кадр не больше чем на π/4. Колесу, винту и гироскопу этот
    // предел не нужен: им разрешено до 10 000 рад/с.
    bool allowFastRotation = false;

    // Однородные тела. Размеры — половины сторон и радиусы, м; плотность — кг/м³, ноль — неподвижное тело. Капсула и
    // цилиндр вытянуты вдоль своей оси Y, halfLength — половина прямой части капсулы.
    static Body box(Vector3 halfExtents, Real density, Vector3 position = {});
    static Body sphere(Real radius, Real density, Vector3 position = {});
    static Body capsule(Real halfLength, Real radius, Real density, Vector3 position = {});
    static Body cylinder(Real halfHeight, Real radius, Real density, Vector3 position = {}, Real rounding = 0);
    // Выпуклая оболочка точек; position — куда поставить начало их осей. Само тело окажется в своём центре масс, а
    // его оси — главными осями инерции.
    static Body hull(const std::vector<Vector3>& points, Real density, Vector3 position = {});

    // Невыпуклое тело составлено из выпуклых частей (CompoundBodyBuilder). Движется оно как одно, а сталкивается
    // каждой частью. Формой shape ему служит шар, охватывающий все части.
    struct Part {
        std::shared_ptr<const ConvexShape> shape;
        Transform placement; // в осях тела
    };
    std::shared_ptr<const std::vector<Part>> parts; // пусто — тело из одной формы
    std::shared_ptr<const DynamicTree> partTree;    // чтобы сосед не перебирал тысячи частей подряд
    int partCount() const { return parts ? int(parts->size()) : 1; }
    Body part(int index) const; // часть как отдельное тело с тем же движением

    // Место формы в осях тела; у части составного тела оно своё, у прочих совпадает с осями.
    Transform placement;
    bool placed = false;

    // Где стоит само тело и где — его форма.
    Transform pose() const { return {position, orientation}; }
    Transform shapePose() const {
        if (!placed) return pose();
        return {position + orientation.rotate(placement.position), orientation * placement.orientation};
    }
    Transform partPose(int index) const {
        if (!parts) return shapePose();
        const Transform& piece = (*parts)[index].placement;
        return {position + orientation.rotate(piece.position), orientation * piece.orientation};
    }
    // Радиус шара вокруг центра масс, в котором лежит вся форма.
    Real boundingRadius() const {
        return shape ? (placed ? placement.position.length() : Real(0)) + shape->boundingRadius() : Real(0);
    }

    // То же тело без формы и частей: копии такого тела не трогают счётчиков ссылок.
    Body withoutShape() const;
};

// Скорость точки тела: v + ω × r.
inline Vector3 pointVelocity(const Body& body, Vector3 point) {
    return body.linearVelocity() + body.angularVelocity().cross(point - body.position);
}

// Толчок J в точке мира: p += J, L += r × J.
inline void applyImpulse(Body& body, Vector3 impulse, Vector3 point) {
    if (body.hasInfiniteMass()) return;
    body.linearMomentum += impulse;
    body.angularMomentum += (point - body.position).cross(impulse);
}

// Сила в точке мира и момент — на следующий шаг.
inline void applyForce(Body& body, Vector3 force, Vector3 point) {
    body.force += force;
    body.torque += (point - body.position).cross(force);
}
inline void applyTorque(Body& body, Vector3 torque) { body.torque += torque; }
inline bool isForced(const Body& body) { return !isZero(body.force) || !isZero(body.torque); }

// Кинетическая энергия: p² / 2m + ½ L · ω.
inline Real kineticEnergyOf(const Body& body) {
    return 0.5 * body.mass.inverseMass * body.linearMomentum.dot(body.linearMomentum) +
           0.5 * body.angularMomentum.dot(body.angularVelocity());
}

} // namespace kp
