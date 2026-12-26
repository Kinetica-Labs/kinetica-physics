#pragma once
// Автомобиль без тел-колёс, как в Jolt (VehicleConstraint): шасси — обычное тело, а каждое колесо — луч вниз
// от места крепления. Длина луча до дороги даёт ход подвески, ход и скорости — силу дороги (WheelContact.hpp).
// Перед каждым шагом мира вызывается apply: он прикладывает эти силы к шасси.

#include "collision/RayCast.hpp"
#include "dynamics/WheelContact.hpp"

#include <vector>

namespace kp {

class World;
enum class BodyId : int;

struct WheelMount {
    Vector3 anchor; // м в осях шасси: +Y вверх, +Z вперёд
    bool steers;
};

struct VehicleInput {
    Real rimSpeed = 0; // м/с, заданная скорость обода каждого ведущего колеса
    Real steering = 0; // рад в пределах ±π/2, положительный угол направляет колёса вправо
};

struct VehicleWheel {
    Vector3 centre, axle; // положение и ось для отображения в мире
    RayHit ground;
    Vector3 force; // Н, сила дороги на шасси в точке ground.point
};

class VehicleConstraint {
public:
    // radius — радиус колеса, restLength — длина ненагруженной подвески, м.
    VehicleConstraint(BodyId chassis, std::vector<WheelMount> mounts, Real radius, Real restLength, WheelSettings tire);

    BodyId chassis() const { return m_chassis; }
    size_t wheelCount() const { return m_mounts.size(); }
    Real radius() const { return m_radius; }

    // Где колесо сейчас, чего касается и с какой силой дорога на него действует.
    VehicleWheel wheel(const World& world, size_t index, VehicleInput input) const;
    void apply(World& world, VehicleInput input) const;

private:
    BodyId m_chassis;
    std::vector<WheelMount> m_mounts;
    Real m_radius, m_restLength; // м, радиус и длина ненагруженной подвески
    WheelContact m_tire;
};

} // namespace kp
