#pragma once
// Толчок цепочки импульсами, приложенными к плечам середины подшага.
//
// В схеме RATTLE импульс приложен к плечам начала подшага, а точки обязаны сойтись в его конце. У лёгких звеньев под
// тяжёлым грузом у таких уравнений бывает, что решения нет, и приближённый ответ прибавляет энергию: висящая цепь
// начинала дрожать. С плечами середины решение есть всегда, и энергии оно не прибавляет (Simo, Tarnow, Wong 1992), но
// немного отнимает, поэтому сюда попадают только толчки, которые иначе не решаются.

#include "LinkedJoint.hpp"
#include "TurnedLinkageMatrix.hpp"

#include <utility>

namespace kp {

struct Matrix3 {
    Real3 x, y, z; // строки
    Real3 apply(Real3 v) const { return {x.dot(v), y.dot(v), z.dot(v)}; }
};

class MidpointPush {
public:
    MidpointPush(const StepArray<LinkedJoint>& joints, const StepArray<std::pair<int, int>>& couplings,
                 const LinkageMatrix& pattern, StepArray<LinkedBody>& bodies, StepArray<PointLockRow>& rows, float h);

    // Скорости — в states, импульсы — в rows. Ответ «нет» — точки за отведённые круги не сошлись, и ни states, ни rows
    // не изменились.
    bool solve(StepArray<BodyState>& states);

private:
    struct MovingBody {
        Real3 velocity, spin;
        Matrix3 inverseInertia; // в осях мира
        Real3 force, torque; // сумма импульсов сочленений и их моментов
        Matrix3 stiffness;   // −∂torque/∂spin: поворот меняет и само плечо
        Matrix3 response;    // прибавка вращения от момента вместе с этой жёсткостью
        Real3 velocityMiss, spinMiss; // чего скоростям не хватает до импульсов
    };
    // Сторона сочленения: знак, с которым импульс действует на тело, и плечо.
    struct Side {
        int body;
        Real sign;
        Float3 arm;
    };

    std::array<Side, 2> sidesOf(const LinkedJoint& joint) const;
    bool isDynamic(const Side& side) const { return m_bodies[size_t(side.body)].data->isDynamic; }
    bool isBounded() const;
    Float3 armShift(const Side& side) const;
    void writeVelocities(StepArray<BodyState>& states);
    Real measureRates(const StepArray<BodyState>& states);
    void gatherImpulses();
    Real measureMisses();
    void buildMatrix(TurnedLinkageMatrix& matrix) const;
    void addResponse(LinkageBlock& block, const LinkedJoint& one, const LinkedJoint& other) const;
    void prepareChange();
    void applyChange();
    void storeImpulses();

    const StepArray<LinkedJoint>& m_joints;
    const StepArray<std::pair<int, int>>& m_couplings;
    const LinkageMatrix& m_pattern;
    StepArray<LinkedBody>& m_bodies;
    StepArray<PointLockRow>& m_rows;
    float m_h;
    StepArray<MovingBody> m_moving;
    StepArray<LinkageRow> m_impulses, m_rates, m_change;
};

} // namespace kp
