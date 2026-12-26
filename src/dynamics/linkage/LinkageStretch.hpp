#pragma once
// Натянутые звенья цепочки (Linkage). Звено, на котором висит груз в тысячу раз тяжелее его, натяжение качает быстрее,
// чем успевает подшаг, и схема взрывается. У таких тел момент инерции на этот кадр увеличен до устойчивого: лёгкое
// звено поворачивается ленивее, а груз этого почти не чувствует.

#include "LinkedBody.hpp"
#include "PointLockRow.hpp"

#include "joints/JointSet.hpp"

namespace kp {

// Моменты инерции, кг·м², при которых натяжение с импульсом impulse, Н·с за подшаг h, с, на плече arm качает тело не
// быстрее, чем успевает подшаг. Оси — главные оси тела.
Vector3 swayInertia(Vector3 arm, Real impulse, float h);
// Поднимает главные моменты инерции тела до least; orientation — его поза в начале кадра.
void raiseInertia(BodySolverData& data, Quaternion orientation, Vector3 least);
// Инерция least (swayInertia) взята с двойным запасом: схема неустойчива, когда она больше настоящей вдвое.
bool isOverstretched(const StepArray<LinkedBody>& bodies, const StepArray<Vector3>& least);

// Готовит тела цепочек linkages к кадру по натяжению прошлого. Если оно вырастет рывком, инерцию поднимет сам толчок.
void steadyOverstretched(const StepArray<StepArray<int>>& linkages, const StepArray<PointLockRow>& rows,
                         const JointSet& joints, const std::vector<Body>& bodies, StepArray<BodySolverData>& data,
                         float h);

} // namespace kp
