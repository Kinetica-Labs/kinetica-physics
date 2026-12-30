#include "world/VehicleConstraint.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace kp {
VehicleConstraint::VehicleConstraint(BodyId chassis, std::vector<WheelMount> mounts, Real radius, Real restLength,
                                     WheelSettings tire)
    : m_chassis(chassis), m_mounts(std::move(mounts)), m_radius(radius), m_restLength(restLength), m_tire(tire) {
    if (int(chassis) < 0 || m_mounts.empty() || !(radius > 0 && restLength > 0) || !std::isfinite(radius + restLength))
        throw std::invalid_argument("invalid vehicle dimensions or chassis");
    for (const WheelMount& mount : m_mounts)
        if (!std::isfinite(mount.anchor.lengthSquare())) throw std::invalid_argument("invalid wheel mount");
}

VehicleWheel VehicleConstraint::wheel(const World& world, size_t index, VehicleInput input) const {
    const WheelMount& mount = m_mounts.at(index);
    if (!world.contains(m_chassis)) return {}; // машину убрали: на её месте может стоять чужое тело
    const Body& body = world.bodies().at(size_t(m_chassis));
    if (!std::isfinite(input.rimSpeed) || !(abs(input.steering) <= kPi / 2))
        throw std::invalid_argument("invalid drive input");
    const SinCos angle = sinCos(mount.steers ? input.steering : 0);
    const Vector3 up = body.orientation.rotate({0, 1, 0});
    const Vector3 heading = body.orientation.rotate({angle.sin, 0, angle.cos});
    const Vector3 anchor = body.pose().point(mount.anchor);
    VehicleWheel result{anchor - m_restLength * up, up.cross(heading), {}, {}};
    const Real reach = m_restLength + m_radius;
    const CastHit hit = castRay(world.bodies(), {anchor, -up, reach}, &body);
    if (!hit) return result;
    const Vector3 normal = hit.normal;
    const Real incidence = up.dot(normal);
    if (incidence <= 0) return result;
    result.ground = hit;
    result.centre = anchor - std::max(Real(0), hit.distance - m_radius) * up;
    // Продольная ось шины лежит в касательной плоскости дороги.
    const Vector3 tangent = heading - heading.dot(normal) * normal;
    const Real length = tangent.length();
    if (length <= 64 * kEpsilon) return result;
    const Vector3 forward = (1 / length) * tangent;
    result.axle = normal.cross(forward);
    const Body& road = world.body(world.idAt(hit.body));
    const Vector3 slip = pointVelocity(body, hit.point) - pointVelocity(road, hit.point);
    const Real compression = (reach - hit.distance) * incidence; // м по нормали дороги
    const auto load = m_tire.forces(compression, -slip.dot(normal), slip.dot(forward) - input.rimSpeed,
                                    slip.dot(result.axle));
    result.force = load.normal * normal + load.longitudinal * forward + load.lateral * result.axle;
    return result;
}

void VehicleConstraint::apply(World& world, VehicleInput input) const {
    if (!world.contains(m_chassis)) return; // машину убрали из мира
    for (size_t i = 0; i < wheelCount(); ++i) {
        const VehicleWheel contact = wheel(world, i, input);
        if (!contact.ground || contact.force.lengthSquare() == 0) continue;
        const BodyId support = world.idAt(contact.ground.body);
        if (world.asleep(m_chassis)) world.wake(m_chassis);
        if (world.asleep(support)) world.wake(support);
        applyForce(world.body(m_chassis), contact.force, contact.ground.point);
        applyForce(world.body(support), -contact.force, contact.ground.point);
    }
}
} // namespace kp
