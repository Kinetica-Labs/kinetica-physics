#include "collision/shapes/VoxelGrid.hpp"

#include <algorithm>

namespace kp {
namespace {

constexpr Voxel kSides[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
constexpr Voxel kCorners[8] = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}, {0, 0, 1}, {1, 0, 1}, {0, 1, 1}, {1, 1, 1}};
constexpr Real kHalfDiagonal = Real(0.87); // половина диагонали вокселя, в его рёбрах
constexpr Real kUnreachable = Real(1e30);  // квадрат расстояния, пока занятый воксель не найден

// Внутри ли треугольника точка (y, z) в проекции вдоль x — по чётности пересечений. Отрезки полуоткрыты: точка на
// общем ребре двух треугольников засчитывается ровно одному из них.
bool isInsideProjection(const Vector3 (&corners)[3], Real y, Real z) {
    bool isInside = false;
    for (int edge = 0; edge < 3; ++edge) {
        const Vector3 a = corners[edge];
        const Vector3 b = corners[(edge + 1) % 3];
        const bool spansZ = (a.z > z) != (b.z > z);
        if (spansZ && y < a.y + (b.y - a.y) * (z - a.z) / (b.z - a.z)) isInside = !isInside;
    }
    return isInside;
}

// Преобразование расстояний вдоль одной прямой: values[q] ← min по v от (q − v)² + values[v]. Ищется нижняя огибающая
// парабол с вершинами v (Felzenszwalb, Huttenlocher, «Distance transforms of sampled functions», Theory of Computing
// 8(19), 2012).
class LineTransform {
public:
    void apply(Real* values, size_t stride, int count) {
        m_height.resize(size_t(count));
        m_vertex.resize(size_t(count));
        m_start.resize(size_t(count) + 1);
        for (int q = 0; q < count; ++q) m_height[q] = values[stride * size_t(q)];
        buildEnvelope(count);

        int parabola = 0;
        for (int q = 0; q < count; ++q) {
            while (m_start[size_t(parabola) + 1] < q) ++parabola;
            const Real apart = Real(q - m_vertex[parabola]);
            values[stride * size_t(q)] = std::min(apart * apart + m_height[m_vertex[parabola]], kUnreachable);
        }
    }

private:
    // Парабола номер n ниже прочих от m_start[n] до m_start[n + 1].
    void buildEnvelope(int count) {
        int last = 0;
        m_vertex[0] = 0;
        m_start[0] = -kUnreachable;
        m_start[1] = kUnreachable;
        for (int q = 1; q < count; ++q) {
            Real start = crossing(q, m_vertex[last]);
            while (last > 0 && start <= m_start[last]) start = crossing(q, m_vertex[--last]);
            ++last;
            m_vertex[last] = q;
            m_start[last] = start;
            m_start[size_t(last) + 1] = kUnreachable;
        }
    }
    // Где пересекаются параболы с вершинами q и r.
    Real crossing(int q, int r) const {
        return ((m_height[q] + Real(q) * q) - (m_height[r] + Real(r) * r)) / (2 * Real(q - r));
    }

    std::vector<Real> m_height;
    std::vector<int> m_vertex;
    std::vector<Real> m_start;
};

} // namespace

Bounds boundsOf(const std::vector<Vector3>& points) {
    Bounds bounds{points[0], points[0]};
    for (const Vector3& p : points) {
        bounds.lower = {std::min(bounds.lower.x, p.x), std::min(bounds.lower.y, p.y), std::min(bounds.lower.z, p.z)};
        bounds.upper = {std::max(bounds.upper.x, p.x), std::max(bounds.upper.y, p.y), std::max(bounds.upper.z, p.z)};
    }
    return bounds;
}

int stepsAcross(Real length, Real step) {
    const int whole = int(length / step);
    return whole * step < length ? whole + 1 : whole;
}

VoxelGrid::VoxelGrid(const TriangleMesh& solid, int resolution) {
    if (solid.vertices.empty() || solid.triangles.empty()) return;

    const Bounds bounds = boundsOf(solid.vertices);
    const Vector3 extent = bounds.upper - bounds.lower;
    const Real largest = std::max({extent.x, extent.y, extent.z});
    if (largest <= 0) return;

    m_low = bounds.lower;
    m_diagonal = extent.length();
    m_edge = largest / Real(resolution);
    m_countX = std::max(1, stepsAcross(extent.x, m_edge));
    m_countY = std::max(1, stepsAcross(extent.y, m_edge));
    m_countZ = std::max(1, stepsAcross(extent.z, m_edge));
    m_isOccupied.assign(size_t(m_countX) * size_t(m_countY) * size_t(m_countZ), 0);

    std::vector<Real> crossings;
    for (int k = 0; k < m_countZ; ++k)
        for (int j = 0; j < m_countY; ++j) fillColumn(solid, j, k, crossings);
    if (m_occupied.empty()) return;

    m_voxelMark.assign(m_isOccupied.size(), 0);
    m_cornerMark.assign(size_t(m_countX + 1) * size_t(m_countY + 1) * size_t(m_countZ + 1), 0);
    measureDistances();
}

// Столбик вокселей (j, k) вдоль x: заняты те, что между нечётным и чётным пересечениями его оси с поверхностью.
// crossings — рабочий массив.
void VoxelGrid::fillColumn(const TriangleMesh& solid, int j, int k, std::vector<Real>& crossings) {
    const Real y = m_low.y + (j + Real(0.5)) * m_edge;
    const Real z = m_low.z + (k + Real(0.5)) * m_edge;

    crossings.clear();
    for (const std::array<int, 3>& triangle : solid.triangles) {
        const Vector3 corners[3] = {solid.vertices[triangle[0]], solid.vertices[triangle[1]],
                                    solid.vertices[triangle[2]]};
        const Vector3 normal = (corners[1] - corners[0]).cross(corners[2] - corners[0]);
        if (normal.x == 0 || !isInsideProjection(corners, y, z)) continue;
        crossings.push_back(corners[0].x - (normal.y * (y - corners[0].y) + normal.z * (z - corners[0].z)) / normal.x);
    }
    std::sort(crossings.begin(), crossings.end());

    for (int i = 0; i < m_countX; ++i) {
        const Real x = m_low.x + (i + Real(0.5)) * m_edge;
        for (size_t entry = 0; entry + 1 < crossings.size(); entry += 2) {
            const bool isInside = x > crossings[entry] && x < crossings[entry + 1];
            if (!isInside) continue;
            m_isOccupied[index({i, j, k})] = 1;
            m_occupied.push_back({i, j, k});
            break;
        }
    }
}

// Точные расстояния до занятых вокселей: преобразование вдоль каждой прямой по x, затем по y, затем по z.
void VoxelGrid::measureDistances() {
    m_squaredDistance.resize(m_isOccupied.size());
    for (size_t v = 0; v < m_isOccupied.size(); ++v) m_squaredDistance[v] = m_isOccupied[v] ? Real(0) : kUnreachable;

    LineTransform line;
    const auto transform = [&](Voxel first, size_t stride, int count) {
        line.apply(&m_squaredDistance[index(first)], stride, count);
    };
    const size_t row = size_t(m_countX);
    const size_t layer = row * size_t(m_countY);
    for (int k = 0; k < m_countZ; ++k)
        for (int j = 0; j < m_countY; ++j) transform({0, j, k}, 1, m_countX);
    for (int k = 0; k < m_countZ; ++k)
        for (int i = 0; i < m_countX; ++i) transform({i, 0, k}, row, m_countY);
    for (int j = 0; j < m_countY; ++j)
        for (int i = 0; i < m_countX; ++i) transform({i, j, 0}, layer, m_countZ);
}

Voxel VoxelGrid::voxelAt(Vector3 point) const {
    const Vector3 place = (1 / m_edge) * (point - m_low);
    return {std::clamp(int(place.x), 0, m_countX - 1), std::clamp(int(place.y), 0, m_countY - 1),
            std::clamp(int(place.z), 0, m_countZ - 1)};
}

Voxel VoxelGrid::nearestCorner(Vector3 point) const {
    const Vector3 place = (1 / m_edge) * (point - m_low);
    return {int(place.x + Real(0.5)), int(place.y + Real(0.5)), int(place.z + Real(0.5))};
}

// Ближе половины диагонали вокселя к телу — значит, касается его.
Real VoxelGrid::distanceToSolid(Vector3 point) const {
    return sqrt(m_squaredDistance[index(voxelAt(point))]) * m_edge - kHalfDiagonal * m_edge;
}

// Объём тела в наборе вокселей, с которым сравнивается объём оболочки набора. Наклонная поверхность в вокселях —
// лесенка, и оболочка, натянутая на углы ступенек, больше самих вокселей, даже когда тело выпукло: повёрнутый брусок
// из-за этого резался на пять частей. На каждую открытую грань вокселя оболочка добавляет не больше половины его
// объёма, и эта доля прощается.
Real VoxelGrid::solidVolumeOf(const std::vector<Voxel>& voxels) const {
    size_t openSides = 0;
    for (const Voxel& voxel : voxels)
        for (const Voxel& side : kSides) openSides += !isOccupied(voxel + side);
    return volumeOf(voxels) + Real(openSides) * m_edge * m_edge * m_edge / 2;
}

std::vector<Vector3> VoxelGrid::outerCorners(const std::vector<Voxel>& voxels) {
    ++m_mark;
    for (const Voxel& voxel : voxels) m_voxelMark[index(voxel)] = m_mark;
    const auto isInSet = [&](Voxel voxel) { return contains(voxel) && m_voxelMark[index(voxel)] == m_mark; };

    std::vector<Vector3> corners;
    for (const Voxel& voxel : voxels) {
        const bool isBuried = std::all_of(std::begin(kSides), std::end(kSides),
                                          [&](const Voxel& side) { return isInSet(voxel + side); });
        if (isBuried) continue;

        for (const Voxel& offset : kCorners) {
            const Voxel corner = voxel + offset;
            int& mark =
                m_cornerMark[size_t(corner.i) +
                             size_t(m_countX + 1) * (size_t(corner.j) + size_t(m_countY + 1) * size_t(corner.k))];
            if (mark == m_mark) continue; // общий угол соседних вокселей уже выдан
            mark = m_mark;
            corners.push_back(lowCorner(corner));
        }
    }
    return corners;
}

std::vector<Vector3> VoxelGrid::innerCorners(const std::vector<Voxel>& voxels) const {
    std::vector<Vector3> corners;
    for (const Voxel& voxel : voxels)
        for (const Voxel& offset : kCorners) {
            const Voxel corner = voxel + offset;
            const bool isInsideSolid = std::all_of(std::begin(kCorners), std::end(kCorners),
                                                   [&](const Voxel& back) { return isOccupied(corner - back); });
            if (isInsideSolid) corners.push_back(lowCorner(corner));
        }
    return corners;
}

} // namespace kp
