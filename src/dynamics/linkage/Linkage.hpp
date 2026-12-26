#pragma once
// Цепочка: подвижные тела, связанные только запертыми точками и ничего не касающиеся, — рука робота в воздухе, маятник,
// четырёхзвенник. Все её сочленения решаются вместе, одной системой, по схеме RATTLE (Андерсен, 1983): толчок до сдвига
// поз сводит точки и оси в позе, куда тела придут за подшаг, а проход после сдвига гасит скорость их расхождения. Такая
// схема энергию не копит и не теряет; мягкие связи по одной отставали от поворота и гасили его: рука из шести шарниров
// теряла три четверти размаха за полминуты.
// С касаниями решать так нельзя: под грузом в десять масс доски жёсткая связь спорит с касаниями и не успокаивается.

#include "LinkageEnergy.hpp"
#include "LinkageMatrix.hpp"
#include "LinkedJoint.hpp"

namespace kp {

class Linkage {
public:
    // members — номера сочленений цепочки в rows.
    Linkage(const StepArray<int>& members, const StepArray<PointLockRow>& rows, const std::vector<Body>& bodies,
            StepArray<BodySolverData>& data, float h);

    // Тела сдвинулись: плечи, оси и матрица — заново. Инерция в rows уже по новой позе.
    void refresh(StepArray<PointLockRow>& rows, const StepArray<BodyState>& states);
    // Толчок: за подшаг h, с, точки и оси сойдутся.
    void push(StepArray<PointLockRow>& rows, StepArray<BodyState>& states, float h);
    // Гасит скорость расхождения точек и осей и снимает лишнюю энергию (LinkageEnergy).
    void stop(StepArray<PointLockRow>& rows, StepArray<BodyState>& states);

private:
    void orderFromEnds(const StepArray<int>& members, const StepArray<PointLockRow>& rows);
    void couple(const StepArray<StepArray<int>>& linksOfBody, const StepArray<int>& order);
    void addCoupling(int j, int k, const StepArray<PointLockRow>& rows);
    void refreshAxes(LinkedJoint& link, PointLockRow& row, const StepArray<BodyState>& states);
    bool settlePush(StepArray<PointLockRow>& rows, StepArray<BodyState>& states, float h);
    void undoPush(StepArray<PointLockRow>& rows, StepArray<BodyState>& states) const;
    void pushStraight(StepArray<PointLockRow>& rows, StepArray<BodyState>& states);
    StepArray<Vector3> steadyInertia(const StepArray<PointLockRow>& rows, float h) const;
    void steady(StepArray<PointLockRow>& rows, const StepArray<BodyState>& states, const StepArray<Vector3>& least,
                Real margin);
    Real solve(StepArray<PointLockRow>& rows, StepArray<BodyState>& states, float h);

    StepArray<int> m_members;
    StepArray<LinkedBody> m_bodies;
    LinkageEnergy m_energy;
    StepArray<LinkedJoint> m_links;             // в порядке исключения
    StepArray<std::pair<int, int>> m_couplings; // пары сочленений с общим подвижным телом, вторая меньше первой
    StepArray<LinkageMatrix> m_matrix;          // одна
    StepArray<LinkageRow> m_impulses;
};

} // namespace kp
