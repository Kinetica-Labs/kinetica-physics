#pragma once
// Измерения отдельным Windows-прибором. Официальный exe для пяти кругов остаётся тем же.
#include <algorithm>
#include <memory>
#include "FrameFpProbe.h"

extern "C" int kpHadTimeOfImpact(b3WorldId world, b3BodyId body);

class BoxContactProbe {
public:
    BoxContactProbe(b3WorldId world, const std::vector<b3BodyId>& ids) : m_world(world), m_ids(ids) {
        const char* path = std::getenv("KP_CONTACT_PROBE");
        const char* selected = std::getenv("KP_PROBE_BODY");
        if (!path || !selected) throw std::runtime_error("KP_CONTACT_PROBE and KP_PROBE_BODY required");
        m_body = std::stoi(selected);
        if (m_body < 0 || size_t(m_body) >= ids.size()) throw std::out_of_range("KP_PROBE_BODY");
        m_file.reset(std::fopen(path, "w"));
        if (!m_file) throw std::runtime_error("contact probe output");
        for (size_t i = 0; i < ids.size(); ++i) indexShapes(int(i));
        const b3MassData mass = b3Body_GetMassData(ids[m_body]);
        std::fprintf(m_file.get(), "mass_kg,%.9g,local_com_m,%.9g,%.9g,%.9g\n",
                     mass.mass, mass.center.x, mass.center.y, mass.center.z);
    }
    void begin() { m_fp.begin(); }
    void record() {
        const unsigned flags = m_fp.finish();
        int hits = 0;
        for (const auto id : m_ids) hits += kpHadTimeOfImpact(m_world, id);
        const auto id = m_ids[m_body];
        const auto center = b3Body_GetWorldCenter(id);
        const auto v = b3Body_GetLinearVelocity(id), w = b3Body_GetAngularVelocity(id);
        std::fprintf(m_file.get(), "fp,%d,mxcsr,%u,step_ms,%.6f\n", m_frame, flags, m_fp.milliseconds());
        std::fprintf(m_file.get(), "frame,%d,toi_count,%d,toi_body,%d,com_m,%.9g,%.9g,%.9g,v_m_s,%.9g,%.9g,%.9g,w_rad_s,%.9g,%.9g,%.9g\n",
                     m_frame, hits, kpHadTimeOfImpact(m_world, id), center.x, center.y, center.z, v.x, v.y, v.z, w.x, w.y, w.z);
        if (m_frame <= m_lastPointFrame) {
            recordSupports(id);
            std::vector<b3ContactData> contacts(size_t(b3Body_GetContactCapacity(id)));
            const int n = b3Body_GetContactData(id, contacts.data(), int(contacts.size()));
            for (int i = 0; i < n; ++i) recordContact(contacts[i]);
        }
        ++m_frame;
    }
private:
    std::unique_ptr<std::FILE, decltype(&std::fclose)> m_file{nullptr, &std::fclose};
    b3WorldId m_world;
    const std::vector<b3BodyId>& m_ids;
    std::map<int, std::pair<int,int>> m_shapes;
    std::vector<std::pair<int,const b3HullData*>> m_hulls;
    FrameFpProbe m_fp;
    int m_frame = 0, m_body = 0;
    int m_lastPointFrame = std::getenv("KP_PROBE_LAST") ? std::stoi(std::getenv("KP_PROBE_LAST")) : 599;

    void indexShapes(int i) {
        const auto id = m_ids[i];
        std::vector<b3ShapeId> shapes(size_t(b3Body_GetShapeCount(id)));
        const int n = b3Body_GetShapes(id, shapes.data(), int(shapes.size()));
        if (n != int(shapes.size())) throw std::runtime_error("incomplete shape list");
        // На входе все формы созданы за один проход, без удалений; меньший id создан раньше.
        std::sort(shapes.begin(), shapes.end(), [](auto a, auto b) { return a.index1 < b.index1; });
        for (int k = 0; k < n; ++k) {
            m_shapes[shapes[k].index1] = {i,k};
            if (i != m_body || b3Shape_GetType(shapes[k]) != b3_hullShape) continue;
            const auto* h = b3Shape_GetHull(shapes[k]);
            m_hulls.emplace_back(k,h);
            std::fprintf(m_file.get(), "hull,%d,vertices,%d,volume_m3,%.9g\n", k, h->vertexCount, h->volume);
        }
    }
    void recordSupports(b3BodyId id) {
        const auto down = b3Body_GetLocalVector(id, {0,-1,0});
        for (const auto& [part,hull] : m_hulls) {
            const auto* vertices = b3GetHullPoints(hull);
            int best = 0;
            for (int j=1; j<hull->vertexCount; ++j)
                if (b3Dot(vertices[j],down) > b3Dot(vertices[best],down)) best=j;
            const auto point = b3Body_GetWorldPoint(id,vertices[best]);
            std::fprintf(m_file.get(), "support_m,%d,%d,%.9g,%.9g,%.9g\n",m_frame,part,point.x,point.y,point.z);
        }
    }
    void recordContact(const b3ContactData& c) {
        const auto a = m_shapes.at(c.shapeIdA.index1), b = m_shapes.at(c.shapeIdB.index1);
        for (int j = 0; j < c.manifoldCount; ++j) {
            const auto& m = c.manifolds[j];
            for (int k = 0; k < m.pointCount; ++k) {
                const auto& p = m.points[k];
                std::fprintf(m_file.get(), "point,%d,%d,%d,%d,%d,normal,%.9g,%.9g,%.9g,gap_m,%.9g,total_Ns,%.9g,anchorA_m,%.9g,%.9g,%.9g\n",
                             m_frame, a.first, a.second, b.first, b.second, m.normal.x, m.normal.y, m.normal.z,
                             p.separation, p.totalNormalImpulse, p.anchorA.x, p.anchorA.y, p.anchorA.z);
            }
        }
    }
};
