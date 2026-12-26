#pragma once
// Упругая сварка: точка тел общая, а относительный поворот держит пружина с демпфером. Из брусков на такой сварке
// получается гнущаяся балка: каждый стык гнётся за отрезок балки между серединами соседних брусков.

#include "joints/Joint.hpp"

namespace kp {

// Прямоугольный отрезок балки вдоль главной оси сочленения x.
struct BeamSection {
    Real length;         // м
    Real height, width;  // м: размеры сечения вдоль осей сочленения y и z
    Real youngModulus;   // Па
    Real shearModulus;   // Па

    // Момент на радиан, Н·м: кручение вокруг x и изгиб вокруг y и z.
    Vector3 turnStiffness() const;
};

class ElasticWeldJoint final : public Joint {
public:
    Vector3 stiffness; // Н·м/рад вокруг осей сочленения
    Vector3 damping;   // Н·м·с/рад

    ElasticWeldJoint(int a, const Body& bodyA, int b, const Body& bodyB, Vector3 anchor, Vector3 axis,
                     Vector3 stiffness, Vector3 damping)
        : Joint(a, bodyA, b, bodyB, anchor, axis), stiffness(stiffness), damping(damping) {}
    std::unique_ptr<Joint> clone() const override { return std::make_unique<ElasticWeldJoint>(*this); }
    std::optional<LineLock> lineLock() const override { return LineLock::elastic; }

protected:
    void build(const Motion& motion, std::vector<Bond>& bonds) const override;
};

} // namespace kp
