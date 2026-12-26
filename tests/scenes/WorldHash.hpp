#pragma once
// Отпечаток мира: FNV-1a по байтам положений, поворотов и импульсов всех тел. Одинаков, только если они равны до бита.

#include "world/World.hpp"

#include <cstdint>
#include <cstring>

namespace kp {

inline std::uint64_t hashOf(const World& world) {
    std::uint64_t value = 1469598103934665603ull;
    const auto add = [&](Real x) {
        unsigned char bytes[sizeof(Real)];
        std::memcpy(bytes, &x, sizeof(Real));
        for (const unsigned char byte : bytes) value = (value ^ byte) * 1099511628211ull;
    };
    for (const Body& body : world.bodies()) {
        for (const Vector3& v : {body.position, body.linearMomentum, body.angularMomentum})
            for (const Real x : {v.x, v.y, v.z}) add(x);
        const Quaternion& q = body.orientation;
        for (const Real x : {q.w, q.x, q.y, q.z}) add(x);
    }
    return value;
}

} // namespace kp
