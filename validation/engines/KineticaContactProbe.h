#pragma once
#include <memory>
#include "FrameFpProbe.h"
#include <world/StepObserver.h>

class KineticaContactProbe {
public:
    explicit KineticaContactProbe(const World& world) : m_world(world) {
        const char* path = std::getenv("KP_CONTACT_PROBE");
        const char* selected = std::getenv("KP_PROBE_BODY");
        if (!path || !selected) throw std::runtime_error("KP_CONTACT_PROBE and KP_PROBE_BODY required");
        m_body = std::stoi(selected);
        const auto& b = world.bodies().at(size_t(m_body));
        m_file.reset(std::fopen(path, "w"));
        if (!m_file) throw std::runtime_error("contact probe output");
        const double mass = b.isStatic() ? 0 : 1 / b.mass.inverseMass;
        std::fprintf(m_file.get(), "mass_kg,%.12g,world_com_m,%.12g,%.12g,%.12g\n", mass, b.position.x, b.position.y, b.position.z);
        for (int i = 0; i < b.partCount(); ++i) {
            const Body part = b.part(i);
            if (const auto* hull = part.shape->hull()) std::fprintf(m_file.get(), "hull,%d,vertices,%zu\n", i, hull->vertices().size());
        }
    }
    void begin() { m_fp.begin(); }
    void record() {
        const unsigned flags = m_fp.finish();
        std::fprintf(m_file.get(), "fp,%d,mxcsr,%u,step_ms,%.6f\n", m_frame, flags, m_fp.milliseconds());
        const auto& b = m_world.bodies()[m_body];
        const auto v = b.linearVelocity(), w = b.angularVelocity();
        std::fprintf(m_file.get(), "frame,%d,com_m,%.9g,%.9g,%.9g,v_m_s,%.9g,%.9g,%.9g,w_rad_s,%.9g,%.9g,%.9g\n",
                     m_frame, b.position.x, b.position.y, b.position.z, v.x, v.y, v.z, w.x, w.y, w.z);
        if (m_frame <= m_lastPointFrame) recordSupports(b);
        if (m_frame <= m_lastPointFrame) for (const auto& pair : StepObserver::contactPairs(m_world)) {
            if (pair.a != m_body && pair.b != m_body) continue;
            const auto n = pair.manifold.normal;
            for (const auto& p : pair.manifold.points) {
                const auto at = 0.5 * (p.onA + p.onB);
                std::fprintf(m_file.get(), "candidate,%d,%d,%d,%d,%d,normal,%.9g,%.9g,%.9g,gap_m,%.9g,midpoint_m,%.9g,%.9g,%.9g\n",
                             m_frame, pair.a, pair.partA, pair.b, pair.partB, n.x, n.y, n.z, p.separation, at.x, at.y, at.z);
            }
        }
        ++m_frame;
    }
private:
    std::unique_ptr<std::FILE, decltype(&std::fclose)> m_file{nullptr, &std::fclose};
    const World& m_world;
    FrameFpProbe m_fp{std::getenv("KP_PROBE_FLUSH") != nullptr};
    int m_frame = 0, m_body = 0;
    int m_lastPointFrame = std::getenv("KP_PROBE_LAST") ? std::stoi(std::getenv("KP_PROBE_LAST")) : 599;
    void recordSupports(const Body& body) {
        for (int i=0; i<body.partCount(); ++i) {
            const Body part = body.part(i);
            if (!part.shape->hull()) continue;
            const auto pose=part.pose();
            auto point=pose.point(part.shape->support(pose.localDirection({0,-1,0})));
            point.y-=part.shape->radius;
            std::fprintf(m_file.get(), "support_m,%d,%d,%.9g,%.9g,%.9g\n",m_frame,i,point.x,point.y,point.z);
        }
    }
};
