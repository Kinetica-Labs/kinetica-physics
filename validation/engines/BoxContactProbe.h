#pragma once
// Измерения отдельным Windows-прибором. Официальный exe для пяти кругов остаётся тем же.
#include <algorithm>
#include <memory>
#include "FrameFpProbe.h"

extern "C" int kpHadTimeOfImpact(b3WorldId world, b3BodyId body);

class BoxContactProbe {
public:
    BoxContactProbe(b3WorldId world, const std::vector<b3BodyId>& ids) : world_(world), ids_(ids) {
        const char* path = std::getenv("KP_CONTACT_PROBE");
        const char* selected = std::getenv("KP_PROBE_BODY");
        if (!path || !selected) throw std::runtime_error("KP_CONTACT_PROBE and KP_PROBE_BODY required");
        body_ = std::stoi(selected);
        if (body_ < 0 || size_t(body_) >= ids.size()) throw std::out_of_range("KP_PROBE_BODY");
        file_.reset(std::fopen(path, "w"));
        if (!file_) throw std::runtime_error("contact probe output");
        for (size_t i = 0; i < ids.size(); ++i) indexShapes(int(i));
        const b3MassData mass = b3Body_GetMassData(ids[body_]);
        std::fprintf(file_.get(), "mass_kg,%.9g,local_com_m,%.9g,%.9g,%.9g\n",
                     mass.mass, mass.center.x, mass.center.y, mass.center.z);
    }
    void begin() { fp_.begin(); }
    void record() {
        const unsigned flags = fp_.finish();
        int hits = 0;
        for (const auto id : ids_) hits += kpHadTimeOfImpact(world_, id);
        const auto id = ids_[body_];
        const auto center = b3Body_GetWorldCenter(id);
        const auto v = b3Body_GetLinearVelocity(id), w = b3Body_GetAngularVelocity(id);
        std::fprintf(file_.get(), "fp,%d,mxcsr,%u,step_ms,%.6f\n", frame_, flags, fp_.milliseconds());
        std::fprintf(file_.get(), "frame,%d,toi_count,%d,toi_body,%d,com_m,%.9g,%.9g,%.9g,v_m_s,%.9g,%.9g,%.9g,w_rad_s,%.9g,%.9g,%.9g\n",
                     frame_, hits, kpHadTimeOfImpact(world_, id), center.x, center.y, center.z, v.x, v.y, v.z, w.x, w.y, w.z);
        if (frame_ <= lastPointFrame_) {
            recordSupports(id);
            std::vector<b3ContactData> contacts(size_t(b3Body_GetContactCapacity(id)));
            const int n = b3Body_GetContactData(id, contacts.data(), int(contacts.size()));
            for (int i = 0; i < n; ++i) recordContact(contacts[i]);
        }
        ++frame_;
    }
private:
    std::unique_ptr<std::FILE, decltype(&std::fclose)> file_{nullptr, &std::fclose};
    b3WorldId world_;
    const std::vector<b3BodyId>& ids_;
    std::map<int, std::pair<int,int>> shapes_;
    std::vector<std::pair<int,const b3HullData*>> hulls_;
    FrameFpProbe fp_;
    int frame_ = 0, body_ = 0;
    int lastPointFrame_ = std::getenv("KP_PROBE_LAST") ? std::stoi(std::getenv("KP_PROBE_LAST")) : 599;

    void indexShapes(int i) {
        const auto id = ids_[i];
        std::vector<b3ShapeId> shapes(size_t(b3Body_GetShapeCount(id)));
        const int n = b3Body_GetShapes(id, shapes.data(), int(shapes.size()));
        if (n != int(shapes.size())) throw std::runtime_error("incomplete shape list");
        // На входе все формы созданы за один проход, без удалений; меньший id создан раньше.
        std::sort(shapes.begin(), shapes.end(), [](auto a, auto b) { return a.index1 < b.index1; });
        for (int k = 0; k < n; ++k) {
            shapes_[shapes[k].index1] = {i,k};
            if (i != body_ || b3Shape_GetType(shapes[k]) != b3_hullShape) continue;
            const auto* h = b3Shape_GetHull(shapes[k]);
            hulls_.emplace_back(k,h);
            std::fprintf(file_.get(), "hull,%d,vertices,%d,volume_m3,%.9g\n", k, h->vertexCount, h->volume);
        }
    }
    void recordSupports(b3BodyId id) {
        const auto down = b3Body_GetLocalVector(id, {0,-1,0});
        for (const auto& [part,hull] : hulls_) {
            const auto* vertices = b3GetHullPoints(hull);
            int best = 0;
            for (int j=1; j<hull->vertexCount; ++j)
                if (b3Dot(vertices[j],down) > b3Dot(vertices[best],down)) best=j;
            const auto point = b3Body_GetWorldPoint(id,vertices[best]);
            std::fprintf(file_.get(), "support_m,%d,%d,%.9g,%.9g,%.9g\n",frame_,part,point.x,point.y,point.z);
        }
    }
    void recordContact(const b3ContactData& c) {
        const auto a = shapes_.at(c.shapeIdA.index1), b = shapes_.at(c.shapeIdB.index1);
        for (int j = 0; j < c.manifoldCount; ++j) {
            const auto& m = c.manifolds[j];
            for (int k = 0; k < m.pointCount; ++k) {
                const auto& p = m.points[k];
                std::fprintf(file_.get(), "point,%d,%d,%d,%d,%d,normal,%.9g,%.9g,%.9g,gap_m,%.9g,total_Ns,%.9g,anchorA_m,%.9g,%.9g,%.9g\n",
                             frame_, a.first, a.second, b.first, b.second, m.normal.x, m.normal.y, m.normal.z,
                             p.separation, p.totalNormalImpulse, p.anchorA.x, p.anchorA.y, p.anchorA.z);
            }
        }
    }
};
