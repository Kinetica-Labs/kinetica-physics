#pragma once
#include <memory>
#include "FrameFpProbe.h"

class KineticaContactProbe {
public:
    explicit KineticaContactProbe(const World& world) : world_(world) {
        const char* path = std::getenv("KP_CONTACT_PROBE");
        const char* selected = std::getenv("KP_PROBE_BODY");
        if (!path || !selected) throw std::runtime_error("KP_CONTACT_PROBE and KP_PROBE_BODY required");
        body_ = std::stoi(selected);
        const auto& b = world.bodies().at(size_t(body_));
        file_.reset(std::fopen(path, "w"));
        if (!file_) throw std::runtime_error("contact probe output");
        const double mass = b.isStatic() ? 0 : 1 / b.mass.inverseMass;
        std::fprintf(file_.get(), "mass_kg,%.12g,world_com_m,%.12g,%.12g,%.12g\n", mass, b.position.x, b.position.y, b.position.z);
        for (int i = 0; i < b.partCount(); ++i) {
            const Body part = b.part(i);
            if (const auto* hull = part.shape->hull()) std::fprintf(file_.get(), "hull,%d,vertices,%zu\n", i, hull->vertices().size());
        }
    }
    void begin() { fp_.begin(); }
    void record() {
        const unsigned flags = fp_.finish();
        std::fprintf(file_.get(), "fp,%d,mxcsr,%u,step_ms,%.6f\n", frame_, flags, fp_.milliseconds());
        const auto& b = world_.bodies()[body_];
        const auto v = b.linearVelocity(), w = b.angularVelocity();
        std::fprintf(file_.get(), "frame,%d,com_m,%.9g,%.9g,%.9g,v_m_s,%.9g,%.9g,%.9g,w_rad_s,%.9g,%.9g,%.9g\n",
                     frame_, b.position.x, b.position.y, b.position.z, v.x, v.y, v.z, w.x, w.y, w.z);
        if (frame_ <= lastPointFrame_) recordSupports(b);
        if (frame_ <= lastPointFrame_) for (const auto& pair : StepObserver::contactPairs(world_)) {
            if (pair.a != body_ && pair.b != body_) continue;
            const auto n = pair.manifold.normal;
            for (const auto& p : pair.manifold.points) {
                const auto at = 0.5 * (p.onA + p.onB);
                std::fprintf(file_.get(), "candidate,%d,%d,%d,%d,%d,normal,%.9g,%.9g,%.9g,gap_m,%.9g,midpoint_m,%.9g,%.9g,%.9g\n",
                             frame_, pair.a, pair.partA, pair.b, pair.partB, n.x, n.y, n.z, p.separation, at.x, at.y, at.z);
            }
        }
        ++frame_;
    }
private:
    std::unique_ptr<std::FILE, decltype(&std::fclose)> file_{nullptr, &std::fclose};
    const World& world_;
    FrameFpProbe fp_{std::getenv("KP_PROBE_FLUSH") != nullptr};
    int frame_ = 0, body_ = 0;
    int lastPointFrame_ = std::getenv("KP_PROBE_LAST") ? std::stoi(std::getenv("KP_PROBE_LAST")) : 599;
    void recordSupports(const Body& body) {
        for (int i=0; i<body.partCount(); ++i) {
            const Body part = body.part(i);
            if (!part.shape->hull()) continue;
            const auto pose=part.pose();
            auto point=pose.point(part.shape->support(pose.localDirection({0,-1,0})));
            point.y-=part.shape->radius;
            std::fprintf(file_.get(), "support_m,%d,%d,%.9g,%.9g,%.9g\n",frame_,i,point.x,point.y,point.z);
        }
    }
};
