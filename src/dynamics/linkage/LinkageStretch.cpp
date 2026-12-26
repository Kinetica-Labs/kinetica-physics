#include "LinkageStretch.hpp"

#include <algorithm>

namespace kp {

// Натянутое сочленение возвращает тело, повёрнутое на малый угол вокруг главной оси e, моментом J/h · |e × r|² / |r|,
// где J — импульс за подшаг, r — плечо. Ответ — h² этого момента по осям, кг·м²: столько же, сколько момент инерции
// тела, у которого квадрат угла колебания за подшаг равен kMostSway: схема устойчива до 4, запас — на рост натяжения.
Vector3 swayInertia(Vector3 arm, Real impulse, float h) {
    constexpr Real kMostSway = 2;
    const Real length = arm.length();
    if (length == 0) return {};
    const Vector3 square{arm.y * arm.y + arm.z * arm.z, arm.x * arm.x + arm.z * arm.z, arm.x * arm.x + arm.y * arm.y};
    return (Real(h) * impulse / (length * kMostSway)) * square;
}

void raiseInertia(BodySolverData& data, Quaternion orientation, Vector3 least) {
    const Float3 inertia = data.principalInertia;
    const Float3 needed = toFloat(least);
    if (!data.isDynamic || (needed.x <= inertia.x && needed.y <= inertia.y && needed.z <= inertia.z)) return;
    const Float3 raised{std::max(inertia.x, needed.x), std::max(inertia.y, needed.y), std::max(inertia.z, needed.z)};
    setPrincipalInertia(data, orientation, raised);
}

bool isOverstretched(const StepArray<LinkedBody>& bodies, const StepArray<Vector3>& least) {
    for (size_t i = 0; i < bodies.size(); ++i) {
        const Vector3 most = 2 * toReal(bodies[i].data->principalInertia);
        if (!bodies[i].data->isDynamic) continue;
        if (least[i].x > most.x || least[i].y > most.y || least[i].z > most.z) return true;
    }
    return false;
}

void steadyOverstretched(const StepArray<StepArray<int>>& linkages, const StepArray<PointLockRow>& rows,
                         const JointSet& joints, const std::vector<Body>& bodies, StepArray<BodySolverData>& data,
                         float h) {
    StepArray<Vector3> least(bodies.size());
    for (const StepArray<int>& members : linkages)
        for (const int member : members) {
            const PointLockRow& row = rows[member];
            const Real impulse = toReal(row.linearImpulse).length();
            least[row.a] += swayInertia(joints[row.index].anchorA, impulse, h);
            least[row.b] += swayInertia(joints[row.index].anchorB, impulse, h);
        }
    for (size_t i = 0; i < bodies.size(); ++i) raiseInertia(data[i], bodies[i].orientation, least[i]);
}

} // namespace kp
