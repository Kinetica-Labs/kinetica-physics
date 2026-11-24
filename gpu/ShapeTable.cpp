#include "ShapeTable.h"

#include <map>

namespace kp::gpu {
namespace {

// Запись формы (ConvexShape::data); вершины многогранника дописываются в общий массив.
ShapeData dataOf(const ConvexShape& shape, std::vector<Vector3>& vertices) {
    ShapeData data = shape.data();
    if (const ConvexHull* hull = shape.hull()) data.firstVertex = int(vertices.size()), vertices.insert(vertices.end(), hull->vertices().begin(), hull->vertices().end());
    return data;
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
        if (fresh) table.shapes.push_back(dataOf(*body.shape, table.vertices));
        table.shapeOf.push_back(at->second);
    }
    return table;
}

} // namespace kp::gpu
