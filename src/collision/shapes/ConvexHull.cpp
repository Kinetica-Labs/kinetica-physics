#include "collision/shapes/ConvexHull.hpp"
#include "collision/shapes/Support.hpp"

#include "collision/shapes/Flat.hpp"
#include "Outline.hpp"

#include <algorithm>
#include <map>
#include <utility>

namespace kp {

ConvexHull::ConvexHull(std::vector<Vector3> vertices, const std::vector<std::vector<int>>& loops)
    : m_vertices(std::move(vertices)) {
    // Ребро tail -> head встречается в обходе одной грани, а head -> tail — в обходе соседней.
    for (Vector3 v : m_vertices) {
        m_extent = std::max(m_extent, v.length());
        m_coreExtents.x = std::max(m_coreExtents.x, abs(v.x));
        m_coreExtents.y = std::max(m_coreExtents.y, abs(v.y));
        m_coreExtents.z = std::max(m_coreExtents.z, abs(v.z));
    }
    std::map<std::pair<int, int>, int> faceOfDirectedEdge;
    for (const std::vector<int>& loop : loops) {
        // Нормаль по Ньюэллу: сумма векторных произведений соседних вершин обхода. Для плоского
        // выпуклого многоугольника это удвоенная площадь, направленная наружу.
        Vector3 areaVector;
        for (size_t i = 0; i < loop.size(); ++i)
            areaVector += m_vertices[loop[i]].cross(m_vertices[loop[(i + 1) % loop.size()]]);
        const Vector3 normal = (1 / areaVector.length()) * areaVector;
        const int face = int(m_faces.size());
        m_faces.push_back({normal, normal.dot(m_vertices[loop[0]]), loop});
        for (size_t i = 0; i < loop.size(); ++i) faceOfDirectedEdge[{loop[i], loop[(i + 1) % loop.size()]}] = face;
    }
    // Каждое ребро записывается один раз — в том направлении, где номер хвоста меньше.
    for (const auto& [directed, face] : faceOfDirectedEdge)
        if (directed.first < directed.second)
            m_edges.push_back(
                {directed.first, directed.second, face, faceOfDirectedEdge.at({directed.second, directed.first})});
    for (const Face& face : m_faces) {
        m_flatFaces.push_back(
            {face.normal, face.offset, int(m_flatLoops.size()), int(face.loop.size()), face.internal});
        m_flatLoops.insert(m_flatLoops.end(), face.loop.begin(), face.loop.end());
    }
}

ConvexHull ConvexHull::box(Vector3 h) {
    // Номер вершины — три бита: x, y, z; единица означает положительную сторону.
    std::vector<Vector3> vertices;
    for (int i = 0; i < 8; ++i) vertices.push_back({i & 1 ? h.x : -h.x, i & 2 ? h.y : -h.y, i & 4 ? h.z : -h.z});
    ConvexHull hull(std::move(vertices), {{0, 4, 6, 2},
                                          {1, 3, 7, 5}, // −x, +x
                                          {0, 1, 5, 4},
                                          {2, 6, 7, 3}, // −y, +y
                                          {0, 2, 3, 1},
                                          {4, 5, 7, 6}}); // −z, +z
    hull.m_isBox = h.x > 0 && h.y > 0 && h.z > 0;
    return hull;
}

// Перебор вершин. При равенстве остаётся вершина с меньшим номером — выбор не зависит ни от чего,
// кроме самих чисел.
Vector3 ConvexHull::support(Vector3 direction) const {
    return hullSupport(m_vertices.data(), int(m_vertices.size()), direction);
}

Flat faceFlatOf(const ConvexHull& hull, const Transform& pose, int face) {
    Flat flat;
    flat.normal = pose.direction(hull.faces()[face].normal);
    for (int vertex : hull.faces()[face].loop) flat.corners.push_back(pose.point(hull.vertices()[vertex]));
    flat.origin = flat.corners[0];
    return flat;
}

std::optional<Flat> ConvexHull::flatTowards(const Transform& pose, Vector3 towards) const {
    const Vector3 local = pose.localDirection(towards);
    int best = 0;
    for (int f = 1; f < int(m_faces.size()); ++f)
        if (m_faces[f].normal.dot(local) > m_faces[best].normal.dot(local)) best = f;
    return faceFlatOf(*this, pose, best);
}

Outline ConvexHull::outlineOver(const Transform& pose, const Flat& flat) const {
    Outline outline;
    outline.rounding = radius;
    // Грань при самой низкой вершине, сильнее всех смотрящая навстречу.
    const Vector3 local = pose.localDirection(flat.normal);
    int lowest = 0, best = -1;
    for (int v = 1; v < int(m_vertices.size()); ++v)
        if (m_vertices[v].dot(local) < m_vertices[lowest].dot(local)) lowest = v;
    for (int f = 0; f < int(m_faces.size()); ++f) {
        const Face& face = m_faces[f];
        if (std::find(face.loop.begin(), face.loop.end(), lowest) == face.loop.end()) continue;
        if (best < 0 || face.normal.dot(local) < m_faces[best].normal.dot(local)) best = f;
    }
    const Flat face = faceFlatOf(*this, pose, best);
    outline.kind = Outline::Kind::Loop;
    outline.points = face.corners;
    outline.normal = face.normal;
    return outline;
}

} // namespace kp
