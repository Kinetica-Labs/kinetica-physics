#pragma once
#include "common.h"
#include <box3d/box3d.h>
#include <map>
#include <stdexcept>

// Построитель программы сравнения применяет тот же порядок направлений, что и окно редактора.
class ReferenceHulls {
public:
    ReferenceHulls() = default;
    ReferenceHulls(const ReferenceHulls&) = delete;
    ReferenceHulls& operator=(const ReferenceHulls&) = delete;
    ~ReferenceHulls() {
        for (const auto& entry : m_hulls) if (entry.second) b3DestroyHull(entry.second);
    }

    const b3HullData* get(const std::vector<V3>& points) {
        std::vector<double> key;
        for (const V3& p : points) key.insert(key.end(), {p.x,p.y,p.z});
        auto& hull=m_hulls[key];
        if (!hull && points.size()<=256) hull=build(points);
        for (int directions : {120,80,48,26})
            if (!hull && int(points.size())>directions) hull=build(extremePoints(points,directions));
        if (!hull) throw std::runtime_error("b3CreateHull: оболочка больше пределов Box3D");
        return hull;
    }

    // Диагностический вход Kinetica, координаты вершин в метрах в исходных осях тела.
    BoxSpec realized(BoxSpec body) {
        for (auto& points : body.hulls) {
            const b3HullData* hull=get(points);
            const b3Vec3* vertices=b3GetHullPoints(hull);
            points.clear();
            for (int i=0; i<hull->vertexCount; ++i) points.push_back({vertices[i].x,vertices[i].y,vertices[i].z});
        }
        return body;
    }
private:
    static b3HullData* build(const std::vector<V3>& points) {
        std::vector<b3Vec3> vertices;
        for (const V3& p : points) vertices.push_back({float(p.x),float(p.y),float(p.z)});
        return b3CreateHull(vertices.data(),int(vertices.size()),B3_MAX_HULL_VERTICES);
    }
    std::map<std::vector<double>,b3HullData*> m_hulls;
};
