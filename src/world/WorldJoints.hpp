#pragma once
// Сочленения двух тел мира, по функции на вид. Точка anchor и ось axis заданы в мире, при нынешних позах тел:
// поставьте тела на места и соедините.
//
//   HingeJoint& door = addHinge(world, frame, leaf, {1, 1, 0}, {0, 1, 0}); // дверь на вертикальной петле
//
// Возвращённая ссылка живёт, пока жив мир: через неё задают привод, пределы хода и пружину. Вид, для которого
// функции здесь нет, добавляет сам мир: world.addJoint<CylindricalJoint>(a, b, anchor, axis).

#include "joints/BallAndSocketJoint.hpp"
#include "joints/CardanJoint.hpp"
#include "joints/CylindricalJoint.hpp"
#include "joints/DistanceJoint.hpp"
#include "joints/ElasticWeldJoint.hpp"
#include "joints/FixedJoint.hpp"
#include "joints/GearJoint.hpp"
#include "joints/HingeJoint.hpp"
#include "joints/PathJoint.hpp"
#include "joints/RackAndPinionJoint.hpp"
#include "joints/SliderJoint.hpp"
#include "joints/TetherJoint.hpp"
#include "world/World.hpp"

#include <vector>

namespace kp {

// Шаровое: общая точка, повороты свободны. axis — ось конуса, если ему зададут предел наклона coneHalfAngle.
inline BallAndSocketJoint& addBallJoint(World& world, BodyId a, BodyId b, Vector3 anchor, Vector3 axis = {1, 0, 0}) {
    return world.addJoint<BallAndSocketJoint>(a, b, anchor, axis);
}
// Шарнир: общая точка и поворот вокруг оси axis.
inline HingeJoint& addHinge(World& world, BodyId a, BodyId b, Vector3 anchor, Vector3 axis) {
    return world.addJoint<HingeJoint>(a, b, anchor, axis);
}
// Ползун: движение вдоль оси axis, поворотов нет.
inline SliderJoint& addSlider(World& world, BodyId a, BodyId b, Vector3 anchor, Vector3 axis) {
    return world.addJoint<SliderJoint>(a, b, anchor, axis);
}
// Жёсткое: тела движутся как одно.
inline FixedJoint& addWeld(World& world, BodyId a, BodyId b, Vector3 anchor) {
    return world.addJoint<FixedJoint>(a, b, anchor);
}
// Упругая сварка вдоль оси axis: stiffness — Н·м/рад, damping — Н·м·с/рад вокруг осей сочленения. Жёсткость отрезка
// балки считает BeamSection.
inline ElasticWeldJoint& addElasticWeld(World& world, BodyId a, BodyId b, Vector3 anchor, Vector3 axis,
                                        Vector3 stiffness, Vector3 damping = {}) {
    return world.addJoint<ElasticWeldJoint>(a, b, anchor, axis, stiffness, damping);
}
// Карданное: общая точка и повороты вокруг двух осей креста; кручение вала передаётся.
inline CardanJoint& addCardan(World& world, BodyId a, BodyId b, Vector3 anchor, Vector3 axis, Vector3 cross) {
    return world.addJoint<CardanJoint>(a, b, anchor, axis, cross);
}
// Зубчатая передача: связывает повороты двух колёс вокруг валов направления shaft. Сами валы держат шарниры.
inline GearJoint& addGear(World& world, BodyId a, BodyId b, Vector3 shaft, int teethA, int teethB) {
    return world.addJoint<GearJoint>(a, b, shaft, teethA, teethB);
}
// Реечная передача: рейка едет вдоль travel, шестерня с делительным радиусом pitchRadius вращается вокруг вала shaft.
// Рейку держит ползун, шестерню — шарнир.
inline RackAndPinionJoint& addRackAndPinion(World& world, BodyId rack, BodyId pinion, Vector3 pivot, Vector3 shaft,
                                            Vector3 travel, Real pitchRadius) {
    return world.addJoint<RackAndPinionJoint>(rack, pinion, pivot, shaft, travel, pitchRadius);
}
// Невесомый стержень между точкой pointA тела a и точкой pointB тела b.
inline DistanceJoint& addDistance(World& world, BodyId a, Vector3 pointA, BodyId b, Vector3 pointB) {
    return world.addJoint<DistanceJoint>(a, b, pointA, pointB);
}
// Упругая привязь между теми же точками: stiffness — Н/м, damping — Н·с/м.
inline TetherJoint& addTether(World& world, BodyId a, Vector3 pointA, BodyId b, Vector3 pointB, Real stiffness,
                              Real damping) {
    return world.addJoint<TetherJoint>(a, b, pointA, pointB, stiffness, damping);
}
// Точка anchor тела b идёт по кривой через точки through, закреплённой в теле a.
inline PathJoint& addPathJoint(World& world, BodyId a, BodyId b, Vector3 anchor, const std::vector<Vector3>& through,
                               bool closed = false) {
    return world.addJoint<PathJoint>(a, b, anchor, through, closed);
}

// Координата шарнира, рад, или ползуна, м.
inline Real coordinate(const World& world, const SingleFreedomJoint& joint) { return joint.coordinate(world.bodies()); }

} // namespace kp
