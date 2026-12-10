#pragma once
// Выпуклый многогранник с явной топологией: вершины, грани, рёбра.
// Топология нужна теореме о разделяющей оси (Sat.h): оси берутся из нормалей граней и из
// пар рёбер, а не из одной лишь опорной функции.

#include <collision/shapes/ConvexShape.h>
#include <collision/shapes/HullView.h>

#include <vector>

namespace kp {

class ConvexHull final : public ConvexShape {
public:
    struct Face {
        Vector3 normal;           // единичная, наружу
        Real offset = 0;     // normal · x = offset на грани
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
    Real boundingRadius() const override { return extent_; }
    ShapeData data() const override { return {ShapeKind::Hull, radius, 0, 0, boundingRadius(), 0, int(vertices_.size())}; }
    const ConvexHull* hull() const override { return this; }
    std::optional<Flat> flatTowards(const Transform& pose, Vector3 towards) const override;
    Outline outlineOver(const Transform& pose, const Flat& flat) const override;
    // Единственная грань, которой тело обращено наружу, или −1. Так устроена призма рельефа
    // (CompoundBodyBuilder::ground): её поверхность — сам треугольник, а боковые грани лежат внутри рельефа,
    // вплотную к соседним призмам. Контакт с таким телом идёт только через наружную грань: иначе
    // брусок, скользящий по полу из треугольников, упирался бы в бок следующей призмы на шве.
    int outerFace = -1;

    const std::vector<Vector3>& vertices() const { return vertices_; }
    const std::vector<Face>& faces() const { return faces_; }
    const std::vector<Edge>& edges() const { return edges_; }

private:
    friend class CompoundBodyBuilder; // отмечает стыки до передачи частей составному телу (markInternal)
    friend HullView viewOf(const ConvexHull& hull);
    friend bool hasSeams(const ConvexHull& hull) { return hull.outerFace >= 0 || hull.internalFaces_; }
    void markInternal(int face) { internalFaces_ = faces_[size_t(face)].internal = flatFaces_[size_t(face)].internal = true; }
    bool internalFaces_ = false;
    Vector3 coreExtents() const override { return coreExtents_; }
    Vector3 coreExtents_;
    std::vector<Vector3> vertices_;
    std::vector<Face> faces_;
    std::vector<Edge> edges_;
    // Те же грани одним куском — обходы подряд в flatLoops_ (HullView, collision/shapes/HullView.h).
    std::vector<HullFace> flatFaces_;
    std::vector<int> flatLoops_;
    Real extent_ = 0;
};

// Многогранник простыми данными (HullCore.h): указатели на массивы самого hull.
inline HullView viewOf(const ConvexHull& hull) {
    return {hull.vertices_.data(), int(hull.vertices_.size()), hull.flatFaces_.data(), int(hull.flatFaces_.size()), hull.flatLoops_.data(),
            hull.edges_.data(), int(hull.edges_.size()), hull.outerFace, hull.extent_};
}

// Грань face многогранника hull в позе pose как плоский элемент.
Flat faceFlatOf(const ConvexHull& hull, const Transform& pose, int face);

} // namespace kp
