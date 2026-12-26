#include "joints/PathJoint.hpp"

namespace kp {
namespace {

std::vector<Vector3> localTo(const Body& body, const std::vector<Vector3>& world) {
    std::vector<Vector3> local;
    for (Vector3 point : world) local.push_back(body.pose().localPoint(point));
    return local;
}

} // namespace

PathJoint::PathJoint(int m_a, const Body& bodyA, int m_b, const Body& bodyB, Vector3 anchor,
                     const std::vector<Vector3>& through, bool closed)
    : SingleFreedomJoint(m_a, bodyA, m_b, bodyB, anchor),
      m_path(std::make_shared<const Path>(localTo(bodyA, through), closed)) {
    // У открытой кривой есть концы: без пределов хода тело съехало бы с неё по касательной.
    if (!closed) {
        lower = 0;
        upper = m_path->length();
    }
    m_rider = bodyB.orientation.conjugate() * bodyA.orientation * frameAt(m_path->closest(anchorA));
}

Quaternion PathJoint::frameAt(Real u) const {
    const Vector3 tangent = m_path->tangent(u);
    const Vector3 normal = m_path->normal(u);
    return Quaternion::fromAxes(tangent, normal, tangent.cross(normal));
}

// Три связи поворота между тройкой кривой и телом b. Из строки запертого поворота вокруг оси e
// вычитается (e · Ω) строк свободы вдоль кривой: столько тройка поворачивается на метр пути. Вторая
// производная: d/dt [(e · Ω) v] = (e · dΩ/ds) v² + (e · Ω) dv/dt — слагаемые от поворота самих e и Ω
// вместе с телом a взаимно уничтожаются.
void PathJoint::followPath(const Motion& m, Real u, Real speed, const Bond& freedom, std::vector<Bond>& bonds) const {
    Motion turning = m;
    turning.frameA = m.bodyA->orientation * frameAt(u);
    turning.frameB = m.bodyB->orientation * m_rider;
    const Vector3 rate = m.bodyA->orientation.rotate(m_path->turning(u));
    const Vector3 change = m.bodyA->orientation.rotate(m_path->turningChange(u));
    const size_t first = bonds.size();
    lockAllTurns(turning, bonds);
    for (size_t k = first; k < bonds.size(); ++k) {
        const Real share = bonds[k].angularB.dot(rate);
        const Real bend = bonds[k].angularB.dot(change);
        bonds[k].linear = -share * freedom.linear;
        bonds[k].angularA = bonds[k].angularA - share * freedom.angularA;
        bonds[k].angularB = bonds[k].angularB - share * freedom.angularB;
        bonds[k].drift -= share * freedom.drift + bend * speed * speed;
    }
}

// Координата — длина дуги до ближайшей точки кривой плюс смещение от неё вдоль касательной. Внутри кривой
// смещение нулевое: ближайшая точка — основание перпендикуляра. За концом открытой кривой ближайшая точка
// стоит в конце, и координата растёт дальше по касательной — предел хода видит, насколько тело ушло за конец.
PathJoint::Place PathJoint::placeOf(Vector3 local) const {
    const Real u = m_path->closest(local);
    return {u, m_path->length(u) + m_path->tangent(u).dot(local - m_path->point(u))};
}

Real PathJoint::coordinate(const Body& bodyA, const Body& bodyB) const {
    return placeOf(bodyA.pose().localPoint(bodyB.pose().point(anchorB))).along;
}

// Сила привода — вдоль касательной, к обоим телам в точке сочленения тела b.
void PathJoint::applyDrive(std::vector<Body>& bodies, Real h) const {
    if (driveForce == 0) return;
    Body& bodyA = bodies[a];
    Body& bodyB = bodies[b];
    const Vector3 at = bodyB.pose().point(anchorB);
    const Vector3 push = (h * driveForce) *
                         bodyA.pose().direction(m_path->tangent(m_path->closest(bodyA.pose().localPoint(at))));
    applyImpulse(bodyB, push, at);
    applyImpulse(bodyA, -1 * push, at);
}

// Точка сочленения тела a — ближайшая точка кривой; связи собираются как у ползуна с осью вдоль
// касательной, поперечным добавляется центростремительное слагаемое.
void PathJoint::build(const Motion& m, std::vector<Bond>& bonds) const {
    const Transform seat = m.bodyA->pose();
    const Place place = placeOf(seat.localPoint(m.pb));
    const Vector3 tangent = seat.direction(m_path->tangent(place.u));
    const Vector3 normal = seat.direction(m_path->normal(place.u));
    const Vector3 bend = seat.direction(m_path->curvature(place.u));
    Motion along = m;
    along.pa = seat.point(m_path->point(place.u));
    const Real speed = tangent.dot(m.pointB - m.pointA); // скорость точки вдоль кривой
    for (Vector3 across : {normal, tangent.cross(normal)}) {
        Bond bond = travelLine(along, across);
        bond.drift -= across.dot(bend) * speed * speed;
        bonds.push_back(bond);
    }
    Bond freedom = travelLine(along, tangent);
    freedom.error = 0;
    if (rotation == PathRotation::Fixed) lockAllTurns(m, bonds);
    if (rotation == PathRotation::FollowPath) followPath(m, place.u, speed, freedom, bonds);
    addFreedomBonds(freedom, place.along, bonds);
}

} // namespace kp
