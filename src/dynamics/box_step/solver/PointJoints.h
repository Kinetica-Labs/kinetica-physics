#pragma once
#include "ContactConstraint.h"
#include <joints/JointSet.h>
#include <math/StepMemory.h>

namespace kp::boxstep {
// Сочленение с запертой точкой — шаровое, шарнир, жёсткое — в подшаге шага как Box3D (revolute_joint.c, weld_joint.c):
// оси и плечи готовятся раз за кадр, ошибка в подшаге — по сдвигу тел deltaPosition и deltaRotation, без пересборки связей.
struct PointJoint {
    int a{}, b{};
    size_t index{};
    TurnLock turns{};
    bool writeA{}, writeB{};
    float invMassA{}, invMassB{};                          // 1/кг
    Symmetric<float> inverseInertiaA, inverseInertiaB, angularMass; // в осях мира, 1/(кг·м²); angularMass = (IA⁻¹ + IB⁻¹)⁻¹
    Rotation<float> frameA, frameB;
    F3 armA, armB, deltaCenter, perpY, perpZ; // плечи от центров тел, м; оси запертых поворотов шарнира
    F3 linear, angular;                       // импульсы, Н·с и Н·м·с; у шарнира angular.x, .y — вдоль perpY, perpZ
};

class PointJoints {
public:
    // Готовит сочленения с запертой точкой, номера прочих дописывает в rest.
    PointJoints(const JointSet& joints, const std::vector<Body>& bodies, const StepArray<BodySolverData>& data,
                const std::vector<std::vector<Real>>& memory, std::vector<size_t>& rest);
    void warmStart(StepArray<BodyState>& states) const;
    void solve(StepArray<BodyState>& states, const Step& step, bool useBias);
    // Импульсы — в память сочленений: тёплый старт следующего кадра.
    void store(std::vector<std::vector<Real>>& memory) const;
    bool empty() const { return m_joints.empty(); }

private:
    StepArray<PointJoint> m_joints;
};
} // namespace kp::boxstep
