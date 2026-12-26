#include "joints/ElasticWeldJoint.hpp"

#include <algorithm>

namespace kp {

// Изгиб: E I / L, I = width · height³ / 12. Кручение: G J / L, где J прямоугольника со сторонами a ≥ b —
// a b³ (1/3 − 0,21 (b / a) (1 − b⁴ / 12 a⁴)) (Young, Budynas, «Roark's Formulas for Stress and Strain», табл. 10.7).
Vector3 BeamSection::turnStiffness() const {
    const Real longer = std::max(height, width);
    const Real shorter = std::min(height, width);
    const Real ratio = shorter / longer;
    const Real torsion = longer * shorter * shorter * shorter *
                         (Real(1) / 3 - Real(0.21) * ratio * (1 - ratio * ratio * ratio * ratio / 12));
    const Real aboutY = height * width * width * width / 12;
    const Real aboutZ = width * height * height * height / 12;
    return (1 / length) * Vector3{shearModulus * torsion, youngModulus * aboutY, youngModulus * aboutZ};
}

void ElasticWeldJoint::build(const Motion& m, std::vector<Bond>& bonds) const {
    for (int k = 0; k < 3; ++k) lockTravel(m, k, bonds);
    const Vector3 bend = rotationVector(m.frameA.conjugate() * m.frameB);
    const Real bends[3] = {bend.x, bend.y, bend.z};
    const Real stiffnessOf[3] = {stiffness.x, stiffness.y, stiffness.z};
    const Real dampingOf[3] = {damping.x, damping.y, damping.z};
    for (int k = 0; k < 3; ++k) {
        Bond spring = turnLine(m, k);
        spring.soft = true;
        spring.stiffness = stiffnessOf[k];
        spring.damping = dampingOf[k];
        spring.stretch = bends[k];
        bonds.push_back(spring);
    }
}

} // namespace kp
