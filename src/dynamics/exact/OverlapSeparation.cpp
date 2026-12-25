#include <math/StepMemory.h>
#include "OverlapSeparation.h"

#include "ContactSolver.h"
#include <dynamics/Integrator.h>

#include <algorithm>

namespace kp {

// Точки контакта меряют зазор от плоскости грани, а у её края тела входят друг в друга и
// мимо этой плоскости: ребро оболочки вдавлено в бок цилиндра на 7,7 мкм, а точка на грани
// показывает 4,8. По таким точкам раздвигание не срабатывало, хотя поиск начала перекрытия,
// который смотрит на истинную глубину, уже не пускал тела дальше, — шаг вставал. Поэтому,
// если истинная глубина больше той, что показывают точки, пара раздвигается по истинной
// нормали на истинную глубину, в самой глубокой своей точке.
bool OverlapSeparation::deepen(std::vector<ContactPair>& pushed) const {
    bool overlapping = false;
    for (ContactPair& pair : pushed) {
        int deepest = -1;
        for (int i = 0; i < pair.manifold.count; ++i)
            if (deepest < 0 || pair.manifold.points[i].separation < pair.manifold.points[deepest].separation)
                deepest = i;
        if (deepest >= 0 && pair.inContact()) {
            const Separation separation = separationOf(m_bodies[pair.a].part(pair.partA),
                                                       m_bodies[pair.b].part(pair.partB));
            if (separation.distance < pair.manifold.points[deepest].separation - kOverlap / 4) {
                ContactPoint point = pair.manifold.points[deepest];
                point.separation = separation.distance;
                pair.manifold.points.clear();
                pair.manifold.add(point);
                pair.manifold.normal = separation.normal;
            }
        }
        for (int i = 0; i < pair.manifold.count; ++i)
            overlapping = overlapping || pair.manifold.points[i].separation < -kOverlap / 2;
    }
    return overlapping;
}

bool OverlapSeparation::separate(const std::vector<ContactPair>& touching) {
    std::vector<ContactPair> pushed = touching;
    // Разошедшееся сочленение возвращается на место тем же способом: сдвигом поз без скорости.
    const bool overlapping = deepen(pushed) || m_joints.largestError(m_bodies) > kOverlap / 2;
    if (!overlapping) return false;

    std::vector<Body> shadows = m_bodies;
    for (Body& shadow : shadows) shadow.linearMomentum = shadow.angularMomentum = {};
    ContactSolver(shadows, pushed, m_up, 0, nullptr, &m_joints).solveOverlap();
    StepArray<Vector3> shifts(m_bodies.size());
    for (size_t i = 0; i < m_bodies.size(); ++i) {
        integratePosition(shadows[i], 1);
        shifts[i] = shadows[i].position - m_bodies[i].position;
        m_bodies[i].position = shadows[i].position;
        m_bodies[i].orientation = shadows[i].orientation;
    }
    keepMomenta(pushed, shifts);
    return true;
}

StepArray<int> OverlapSeparation::freeGroups(const std::vector<ContactPair>& pairs) const {
    StepArray<int> group(m_bodies.size());
    for (size_t i = 0; i < group.size(); ++i) group[i] = int(i);
    const auto root = [&](int i) {
        while (group[i] != i) i = group[i] = group[group[i]];
        return i;
    };
    const auto link = [&](int a, int b) { group[size_t(std::max(root(a), root(b)))] = std::min(root(a), root(b)); };
    for (const ContactPair& pair : pairs)
        if (pair.manifold.count > 0) link(pair.a, pair.b);
    for (const Joint& joint : m_joints) link(joint.a, joint.b);
    StepArray<char> grounded(m_bodies.size(), 0);
    for (size_t i = 0; i < m_bodies.size(); ++i)
        if (m_bodies[i].isStatic()) grounded[root(int(i))] = 1;
    StepArray<int> roots(m_bodies.size());
    for (size_t i = 0; i < roots.size(); ++i) roots[i] = grounded[root(int(i))] ? -1 : root(int(i));
    return roots;
}

void OverlapSeparation::keepMomenta(const std::vector<ContactPair>& pairs, const StepArray<Vector3>& shifts) {
    const StepArray<int> group = freeGroups(pairs);
    const auto root = [&](int i) { return group[i]; };
    for (int g = 0; g < int(m_bodies.size()); ++g) {
        if (root(g) != g) continue;
        Real mass = 0;
        Vector3 centre, lost;
        for (size_t i = 0; i < m_bodies.size(); ++i)
            if (root(int(i)) == g) {
                mass += 1 / m_bodies[i].mass.inverseMass;
                centre += (1 / m_bodies[i].mass.inverseMass) * m_bodies[i].position;
                lost += shifts[i].cross(m_bodies[i].linearMomentum);
            }
        if (lost.dot(lost) == 0) continue;
        centre = (1 / mass) * centre;
        PairFriction::Response inertia{};
        const auto momentsOf = [](const Body& body) {
            return Vector3{1 / body.mass.inverseInertia.x, 1 / body.mass.inverseInertia.y,
                           1 / body.mass.inverseInertia.z};
        };
        const auto spun = [&](const Body& body, Vector3 w) {
            return body.orientation.rotate(momentsOf(body).scaled(body.orientation.rotateInverse(w)));
        };
        const Vector3 axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        for (size_t i = 0; i < m_bodies.size(); ++i) {
            if (root(int(i)) != g) continue;
            const Vector3 d = m_bodies[i].position - centre;
            for (int c = 0; c < 3; ++c) {
                const Vector3 column = (1 / m_bodies[i].mass.inverseMass) * d.cross(axes[c].cross(d)) +
                                       spun(m_bodies[i], axes[c]);
                inertia[0][c] += column.x;
                inertia[1][c] += column.y;
                inertia[2][c] += column.z;
            }
        }
        const PairFriction::Response inverse = PairFriction::inverted(inertia);
        const Vector3 turn{-(inverse[0][0] * lost.x + inverse[0][1] * lost.y + inverse[0][2] * lost.z),
                           -(inverse[1][0] * lost.x + inverse[1][1] * lost.y + inverse[1][2] * lost.z),
                           -(inverse[2][0] * lost.x + inverse[2][1] * lost.y + inverse[2][2] * lost.z)};
        for (size_t i = 0; i < m_bodies.size(); ++i) {
            if (root(int(i)) != g) continue;
            m_bodies[i].linearMomentum += (1 / m_bodies[i].mass.inverseMass) *
                                          turn.cross(m_bodies[i].position - centre);
            m_bodies[i].angularMomentum += spun(m_bodies[i], turn);
        }
    }
}

} // namespace kp
