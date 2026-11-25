#include "ShapeTable.h"

#include <map>

namespace kp::gpu {
namespace {

// Запись формы (ConvexShape::data); вершины, грани, обходы и рёбра многогранника дописываются в общие массивы.
void add(const ConvexShape& shape, ShapeTable& table) {
    ShapeData data = shape.data();
    HullRecord hull;
    if (const ConvexHull* convex = shape.hull()) {
        const HullView view = viewOf(*convex);
        data.firstVertex = int(table.vertices.size());
        hull = {int(table.faces.size()), view.faceCount, int(table.loops.size()), int(table.edges.size()), view.edgeCount, view.outerFace};
        const HullFace& last = view.faces[view.faceCount - 1];
        table.vertices.insert(table.vertices.end(), view.vertices, view.vertices + view.vertexCount);
        table.faces.insert(table.faces.end(), view.faces, view.faces + view.faceCount);
        table.loops.insert(table.loops.end(), view.loops, view.loops + last.first + last.count);
        table.edges.insert(table.edges.end(), view.edges, view.edges + view.edgeCount);
    }
    table.shapes.push_back(data), table.hulls.push_back(hull);
}

} // namespace

ShapeTable ShapeTable::of(const std::vector<Body>& bodies) {
    ShapeTable table;
    std::map<const ConvexShape*, int> known; // только для поиска: номер — по порядку появления
    for (const Body& body : bodies) {
        if (!body.shape) {
            table.shapeOf.push_back(-1);
            continue;
        }
        const auto [at, fresh] = known.emplace(body.shape.get(), int(table.shapes.size()));
        if (fresh) add(*body.shape, table);
        table.shapeOf.push_back(at->second);
    }
    return table;
}

} // namespace kp::gpu
