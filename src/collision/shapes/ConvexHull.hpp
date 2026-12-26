#pragma once
// Выпуклый многогранник с явной топологией: вершины, грани, рёбра.
// Топология нужна теореме о разделяющей оси (Sat.hpp): оси берутся из нормалей граней и из
// пар рёбер, а не из одной лишь опорной функции.

#include "collision/shapes/ConvexShape.hpp"
#include "collision/shapes/HullView.hpp"

#include <memory>
#include <vector>

namespace kp {

struct Facet;

class ConvexHull final : public ConvexShape {
public:
    struct Face {
        Vector3 normal;        // единичная, наружу
        Real offset = 0;       // normal · x = offset на грани
        std::vector<int> loop; // вершины против часовой стрелки, если смотреть снаружи
        bool internal = false; // вся грань закрыта соседней частью того же составного тела
    };
    using Edge = HullEdge; // вершины tail -> head (направление — как в обходе грани left), грани left и right

    // Грани задаются обходами вершин; плоскости и рёбра выводятся из них.
    ConvexHull(std::vector<Vector3> vertices, const std::vector<std::vector<int>>& loops);

    // Брусок с полуразмерами h.
    static ConvexHull box(Vector3 h);

    // Выпуклая оболочка облака точек (QuickHull.cpp). Точки внутри оболочки отбрасываются,
    // треугольники в одной плоскости сливаются в многоугольные грани. tolerance — расстояние, на
    // котором точка считается лежащей в плоскости грани, м; ноль — 10⁻⁹ от размера облака. Для
    // сетки с шумом его стоит задать величиной шума, иначе плоская сторона детали распадётся на
    // треугольники. Бросает std::invalid_argument, если точки лежат в одной плоскости.
    static ConvexHull fromPoints(const std::vector<Vector3>& points, Real tolerance = 0);

    Vector3 support(Vector3 direction) const override;
    Real boundingRadius() const override { return m_extent; }
    ShapeData data() const override {
        return {ShapeKind::Hull, radius, 0, 0, boundingRadius(), 0, int(m_vertices.size())};
    }
    const ConvexHull* hull() const override { return this; }
    std::optional<Flat> flatTowards(const Transform& pose, Vector3 towards) const override;
    Outline outlineOver(const Transform& pose, const Flat& flat) const override;
    // Единственная грань, которой тело обращено наружу, или −1. Так устроена призма рельефа
    // (CompoundBodyBuilder::ground): её поверхность — сам треугольник, а боковые грани лежат внутри рельефа,
    // вплотную к соседним призмам. Контакт с таким телом идёт только через наружную грань: иначе
    // брусок, скользящий по полу из треугольников, упирался бы в бок следующей призмы на шве.
    int outerFace = -1;
    std::shared_ptr<const Facet> facet; // эта грань призмы рельефа — треугольник
    // Полуразмеры, если это брусок (box) с центром в начале осей и без стыков; иначе nullptr.
    const Vector3* boxHalf() const {
        return m_isBox && !m_internalFaces && outerFace < 0 && radius == 0 ? &m_coreExtents : nullptr;
    }

    const std::vector<Vector3>& vertices() const { return m_vertices; }
    const std::vector<Face>& faces() const { return m_faces; }
    const std::vector<Edge>& edges() const { return m_edges; }

private:
    friend class CompoundBodyBuilder; // отмечает стыки до передачи частей составному телу (markInternal)
    friend HullView viewOf(const ConvexHull& hull);
    friend bool hasSeams(const ConvexHull& hull) { return hull.outerFace >= 0 || hull.m_internalFaces; }
    void markInternal(int face) { m_internalFaces = m_faces[face].internal = m_flatFaces[face].internal = true; }
    bool m_internalFaces = false, m_isBox = false;
    Vector3 coreExtents() const override { return m_coreExtents; }
    Vector3 m_coreExtents;
    std::vector<Vector3> m_vertices;
    std::vector<Face> m_faces;
    std::vector<Edge> m_edges;
    // Те же грани одним куском — обходы подряд в m_flatLoops (HullView, collision/shapes/HullView.hpp).
    std::vector<HullFace> m_flatFaces;
    std::vector<int> m_flatLoops;
    Real m_extent = 0;
};

// Многогранник простыми данными (SeparatingAxis.hpp): указатели на массивы самого hull.
inline HullView viewOf(const ConvexHull& hull) {
    return {hull.m_vertices.data(),
            int(hull.m_vertices.size()),
            hull.m_flatFaces.data(),
            int(hull.m_flatFaces.size()),
            hull.m_flatLoops.data(),
            hull.m_edges.data(),
            int(hull.m_edges.size()),
            hull.outerFace,
            hull.m_extent};
}

// Грань face многогранника hull в позе pose как плоский элемент.
Flat faceFlatOf(const ConvexHull& hull, const Transform& pose, int face);

} // namespace kp
