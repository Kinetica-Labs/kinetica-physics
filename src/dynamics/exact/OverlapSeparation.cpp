#include "OverlapSeparation.hpp"

#include "ContactSolver.hpp"
#include "dynamics/Integrator.hpp"
#include "math/DisjointSets.hpp"
#include "memory/StepMemory.hpp"

namespace kp {
namespace {

Real massOf(const Body& body) { return 1 / body.mass.inverseMass; }

// I w, оси мира.
Vector3 inertiaTimes(const Body& body, Vector3 w) {
    const Vector3 inverse = body.mass.inverseInertia;
    const Vector3 moments{1 / inverse.x, 1 / inverse.y, 1 / inverse.z};
    return body.orientation.rotate(moments.scaled(body.orientation.rotateInverse(w)));
}

// Тензор инерции группы тел вокруг её центра масс.
PairFriction::Response inertiaAbout(Vector3 centre, const std::vector<Body>& bodies, const StepArray<int>& members) {
    const Vector3 axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    PairFriction::Response inertia{};
    for (int i : members) {
        const Vector3 arm = bodies[i].position - centre;
        for (int c = 0; c < 3; ++c) {
            const Vector3 column = massOf(bodies[i]) * arm.cross(axes[c].cross(arm)) + inertiaTimes(bodies[i], axes[c]);
            inertia[0][c] += column.x;
            inertia[1][c] += column.y;
            inertia[2][c] += column.z;
        }
    }
    return inertia;
}

Vector3 times(const PairFriction::Response& m, Vector3 v) {
    return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z, m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
}

} // namespace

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
        integratePose(shadows[i], 1);
        shifts[i] = shadows[i].position - m_bodies[i].position;
        m_bodies[i].position = shadows[i].position;
        m_bodies[i].orientation = shadows[i].orientation;
    }
    keepMomenta(pushed, shifts);
    return true;
}

StepArray<int> OverlapSeparation::freeGroups(const std::vector<ContactPair>& pairs) const {
    DisjointSets groups(m_bodies.size());
    for (const ContactPair& pair : pairs)
        if (pair.manifold.count > 0) groups.unite(pair.a, pair.b);
    for (const Joint& joint : m_joints) groups.unite(joint.a, joint.b);

    const StepArray<int> roots = groups.roots();
    StepArray<char> grounded(m_bodies.size(), 0);
    for (size_t i = 0; i < m_bodies.size(); ++i)
        if (m_bodies[i].hasInfiniteMass()) grounded[roots[i]] = 1;
    StepArray<int> freeRoots = roots;
    for (int& root : freeRoots)
        if (grounded[root]) root = -1;
    return freeRoots;
}

void OverlapSeparation::keepMomenta(const std::vector<ContactPair>& pairs, const StepArray<Vector3>& shifts) {
    const StepArray<int> group = freeGroups(pairs);
    StepArray<int> members;
    for (int root = 0; root < int(m_bodies.size()); ++root) {
        if (group[root] != root) continue;

        members.clear();
        for (int i = root; i < int(m_bodies.size()); ++i)
            if (group[i] == root) members.push_back(i);
        returnMomentum(members, shifts);
    }
}

void OverlapSeparation::returnMomentum(const StepArray<int>& members, const StepArray<Vector3>& shifts) {
    Real mass = 0;
    Vector3 centre;
    Vector3 lost; // момент импульса, который изменили сдвиги: Σ Δr × p
    for (int i : members) {
        const Body& body = m_bodies[i];
        mass += massOf(body);
        centre += massOf(body) * body.position;
        lost += shifts[i].cross(body.linearMomentum);
    }
    if (lost.dot(lost) == 0) return;
    centre = (1 / mass) * centre;

    const Vector3 turn = -times(PairFriction::inverted(inertiaAbout(centre, m_bodies, members)), lost);
    for (int i : members) {
        Body& body = m_bodies[i];
        body.linearMomentum += massOf(body) * turn.cross(body.position - centre);
        body.angularMomentum += inertiaTimes(body, turn);
    }
}

} // namespace kp
