#pragma once
// Тело нашего движка (body/Body.h) из BoxSpec общих сцен (common.h) — для движка на CPU (ours.cpp) и на карте (gpu.cpp). Брусок —
// Body::box; тело из оболочек и шаров — составное из Body::hull по точкам и Body::sphere в осях тела (CompoundBodyBuilder находит
// центр масс и главные оси): прототип один на набор частей и плотность, копии делят формы кусков.
#include "common.h"

#include <body/CompoundBodyBuilder.h>
#include <joints/SingleFreedomJoint.h>

#include <map>

// Привод и пределы сочленения сцены (JointSpec) — в поля сочленения движка.
inline void drive(kp::SingleFreedomJoint& joint, const JointSpec& j) {
    if (j.strength > 0) joint.holdSpeed = true, joint.driveSpeed = j.speed, joint.driveStrength = j.strength;
    if (j.lower < j.upper) joint.lower = j.lower, joint.upper = j.upper;
}

class BodyMaker {
public:
    kp::Body operator()(const BoxSpec& b) {
        kp::Body body = shaped(b);
        body.friction = b.friction, body.restitution = b.restitution, body.filter.group = b.group;
        return body;
    }

private:
    std::map<std::vector<double>, kp::Body> m_prototypes;

    kp::Body shaped(const BoxSpec& b) {
        const kp::Quaternion turn{b.turn.w, b.turn.x, b.turn.y, b.turn.z};
        const kp::Vector3 at{b.at.x, b.at.y, b.at.z};
        if (!compound(b)) {
            kp::Body body = kp::Body::box({b.half.x, b.half.y, b.half.z}, b.density, at);
            body.orientation = turn;
            return body;
        }
        kp::Body body = prototype(b);
        body.position = at + turn.rotate(body.position), body.orientation = turn * body.orientation;
        return body;
    }

    const kp::Body& prototype(const BoxSpec& b) {
        std::vector<double> key{b.density};
        for (const std::vector<V3>& hull : b.hulls) {
            key.push_back(1e300); // граница оболочек
            for (const V3& p : hull) key.insert(key.end(), {p.x, p.y, p.z});
        }
        for (const auto& [centre, radius] : b.balls) key.insert(key.end(), {1e301, centre.x, centre.y, centre.z, radius});
        if (const auto known = m_prototypes.find(key); known != m_prototypes.end()) return known->second;
        std::vector<kp::Body> pieces;
        for (const std::vector<V3>& hull : b.hulls) {
            std::vector<kp::Vector3> points;
            for (const V3& p : hull) points.push_back({p.x, p.y, p.z});
            pieces.push_back(kp::Body::hull(points, b.density));
        }
        for (const auto& [centre, radius] : b.balls) pieces.push_back(kp::Body::sphere(radius, b.density, {centre.x, centre.y, centre.z}));
        return m_prototypes.emplace(key, kp::CompoundBodyBuilder::compound(pieces)).first->second;
    }
};
