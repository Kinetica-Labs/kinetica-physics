// Ход разбиения читается по Decomposer::run: заполнить тело вокселями, разрезать на почти выпуклые области, подогнать
// оболочку каждой к настоящей поверхности, слить лишние части и убрать лишние вершины.

#include "collision/shapes/ConvexDecomposition.hpp"

#include "collision/shapes/ConvexHull.hpp"
#include "collision/shapes/VoxelGrid.hpp"

#include <algorithm>
#include <limits>
#include <optional>
#include <stdexcept>

namespace kp {
namespace {

using Voxels = std::vector<Voxel>;
using Points = std::vector<Vector3>;

constexpr Real kFar = std::numeric_limits<Real>::infinity();
constexpr Real kLeastVolume = Real(1e-30); // м³: делитель не должен быть нулём
constexpr int kLeastResolution = 4;        // вокселей вдоль наибольшего размера тела
constexpr int kLeastHullVertices = 8;
constexpr size_t kIndivisibleRegion = 8; // вокселей: меньшие области не режутся
constexpr int kMostFaceSteps = 16;       // точек вдоль стороны треугольника, когда ищется выступ оболочки

// Оболочка облака точек, если оно не плоское.
std::optional<ConvexHull> hullOf(const Points& points) {
    if (points.size() < 4) return std::nullopt;
    try {
        return ConvexHull::fromPoints(points);
    } catch (const std::invalid_argument&) {
        return std::nullopt;
    }
}

Real volumeOf(const ConvexHull& hull) {
    const Points& vertices = hull.vertices();
    Real volume = 0;
    for (const ConvexHull::Face& face : hull.faces())
        for (size_t i = 1; i + 1 < face.loop.size(); ++i) {
            const Vector3 across = vertices[face.loop[i]].cross(vertices[face.loop[i + 1]]);
            volume += vertices[face.loop[0]].dot(across) / 6;
        }
    return volume;
}

// Точки треугольника abc сеткой с шагом в долю 1 / steps его сторон.
template<class Visit> void visitTriangle(Vector3 a, Vector3 b, Vector3 c, int steps, const Visit& visit) {
    for (int u = 0; u <= steps; ++u)
        for (int v = 0; u + v <= steps; ++v) visit(a + (Real(u) / steps) * (b - a) + (Real(v) / steps) * (c - a));
}

Real longestSide(Vector3 a, Vector3 b, Vector3 c) {
    return std::max({(b - a).length(), (c - a).length(), (c - b).length()});
}

// На сколько точка выступает за оболочку, м.
Real heightAbove(const ConvexHull& hull, Vector3 point) {
    Real height = -kFar;
    for (const ConvexHull::Face& face : hull.faces()) height = std::max(height, face.normal.dot(point) - face.offset);
    return height;
}

// Крайние вершины вдоль шести осей и восьми диагоналей куба, каждая один раз.
std::vector<int> extremeVertices(const Points& vertices) {
    const Vector3 directions[] = {{1, 0, 0},   {-1, 0, 0}, {0, 1, 0},   {0, -1, 0},   {0, 0, 1},
                                  {0, 0, -1},  {-1, 1, 1}, {1, 1, 1},   {-1, -1, -1}, {1, -1, -1},
                                  {-1, 1, -1}, {1, 1, -1}, {-1, -1, 1}, {1, -1, 1}};
    std::vector<int> chosen;
    for (const Vector3& direction : directions) {
        const auto isLower = [&](Vector3 a, Vector3 b) { return direction.dot(a) < direction.dot(b); };
        const int farthest = int(std::max_element(vertices.begin(), vertices.end(), isLower) - vertices.begin());
        if (std::find(chosen.begin(), chosen.end(), farthest) == chosen.end()) chosen.push_back(farthest);
    }
    return chosen;
}

// Не больше limit вершин оболочки. Начало — крайние вершины; затем каждый раз добавляется та, что дальше всех
// выступает за нынешнюю оболочку, — так при любом числе вершин ошибка наименьшая из достижимых жадным выбором.
Points withFewerVertices(const ConvexHull& hull, int limit) {
    const Points& vertices = hull.vertices();
    if (int(vertices.size()) <= limit) return vertices;

    Points kept;
    for (const int vertex : extremeVertices(vertices)) kept.push_back(vertices[vertex]);

    while (int(kept.size()) < limit) {
        const std::optional<ConvexHull> current = hullOf(kept);
        if (!current) return vertices;

        const Vector3* farthest = nullptr;
        Real most = 0;
        for (const Vector3& vertex : vertices) {
            const Real height = heightAbove(*current, vertex);
            if (height > most) {
                most = height;
                farthest = &vertex;
            }
        }
        if (!farthest) break;
        kept.push_back(*farthest);
    }
    return kept;
}

// Плоскость разреза: поперёк оси axis, перед слоем вокселей номер layer.
struct Cut {
    int axis = 0, layer = 0;
    bool isBelow(Voxel voxel) const { return voxel.along(axis) < layer; }
};

struct Halves {
    Voxels below, above;
};
Halves divided(const Voxels& voxels, Cut cut) {
    Halves halves;
    for (const Voxel& voxel : voxels) (cut.isBelow(voxel) ? halves.below : halves.above).push_back(voxel);
    return halves;
}

// Брусок, охватывающий набор вокселей.
struct VoxelBounds {
    int lowest[3] = {}, highest[3] = {}, count = 0;

    void add(Voxel voxel) {
        for (int axis = 0; axis < 3; ++axis) {
            const int at = voxel.along(axis);
            lowest[axis] = count ? std::min(lowest[axis], at) : at;
            highest[axis] = count ? std::max(highest[axis], at) : at;
        }
        ++count;
    }
    // Сколько вокселей бруска набор не занимает.
    Real emptiness() const {
        Real box = 1;
        for (int axis = 0; axis < 3; ++axis) box *= Real(highest[axis] - lowest[axis] + 1);
        return box - Real(count);
    }
};

// Разрез, после которого в брусках, охватывающих половины, меньше всего пустоты.
std::optional<Cut> emptiestCut(const Voxels& voxels) {
    VoxelBounds whole;
    for (const Voxel& voxel : voxels) whole.add(voxel);

    std::optional<Cut> best;
    Real least = kFar;
    for (int axis = 0; axis < 3; ++axis)
        for (int layer = whole.lowest[axis] + 1; layer <= whole.highest[axis]; ++layer) {
            const Cut cut{axis, layer};
            VoxelBounds below, above;
            for (const Voxel& voxel : voxels) (cut.isBelow(voxel) ? below : above).add(voxel);
            if (below.count == 0 || above.count == 0) continue;

            const Real emptiness = below.emptiness() + above.emptiness();
            if (emptiness < least) {
                least = emptiness;
                best = cut;
            }
        }
    return best;
}

class Decomposer {
public:
    Decomposer(const TriangleMesh& solid, const DecompositionLimits& limits)
        : m_solid(solid),
          m_limits(limits),
          m_grid(solid, std::max(limits.resolution, kLeastResolution)),
          m_solidVolume(m_grid.volumeOf(m_grid.occupied())),
          m_gapTolerance(std::max(limits.gap * m_grid.diagonal(), m_grid.edge())) {}

    std::vector<Points> run();

private:
    // Где оболочка глубже всего выступает в пустоту.
    struct Notch {
        Real depth = 0; // м
        Vector3 at;
    };
    // Область вокселей, которую, возможно, ещё предстоит резать.
    struct Region {
        Voxels voxels;
        Real concavity = 0; // единица — на пределе допуска
        int cutsBefore = 0;
        Notch notch;
    };
    struct Part {
        Points points;
        Real solidVolume = 0;
        ConvexHull hull;
    };

    std::vector<Voxels> cutIntoRegions();
    Region regionOf(Voxels voxels, int cutsBefore);
    std::optional<Cut> cutOf(const Region& region);
    std::optional<Cut> cutThroughNotch(const Region& region);

    std::vector<Points> fitToSurface(const std::vector<Voxels>& regions) const;
    int ownerOf(Vector3 point, const std::vector<int>& owners) const;

    void mergeNeighbours(std::vector<Part>& parts) const;
    Real concavityOfUnion(const Part& a, const Part& b) const;

    Notch deepestNotch(const ConvexHull& hull) const;
    Real concavityOf(const ConvexHull& hull, Real solidVolume, Real notchDepth) const;

    const TriangleMesh& m_solid;
    const DecompositionLimits& m_limits;
    VoxelGrid m_grid;
    Real m_solidVolume;  // м³
    Real m_gapTolerance; // м: мельче вокселя сетка не различает
};

std::vector<Points> Decomposer::run() {
    if (m_grid.occupied().empty()) return {};

    const std::vector<Voxels> regions = cutIntoRegions();
    const std::vector<Points> surfaces = fitToSurface(regions);

    std::vector<Part> parts;
    for (size_t r = 0; r < regions.size(); ++r) {
        const std::optional<ConvexHull> hull = hullOf(surfaces[r]);
        if (!hull) continue;
        // Оболочка объединения — оболочка вершин оболочек, поэтому дальше нужны только вершины.
        parts.push_back({hull->vertices(), m_grid.solidVolumeOf(regions[r]), *hull});
    }
    mergeNeighbours(parts);

    std::vector<Points> result;
    const int mostVertices = std::max(m_limits.maxHullVertices, kLeastHullVertices);
    for (const Part& part : parts) result.push_back(withFewerVertices(part.hull, mostVertices));
    return result;
}

// Насколько оболочка выступает в пустоту: наибольшее расстояние от её поверхности до тела. Это то, что чувствует
// другое тело: оболочка может добавить много объёма тонким слоем, которого не коснуться, или мало — хордой поперёк
// отверстия кольца, на которой повиснет звено цепи. Поверхность просматривается с шагом в воксель.
Decomposer::Notch Decomposer::deepestNotch(const ConvexHull& hull) const {
    Notch deepest;
    const auto visit = [&](Vector3 point) {
        const Real depth = m_grid.distanceToSolid(point);
        if (depth > deepest.depth) deepest = {depth, point};
    };
    for (const ConvexHull::Face& face : hull.faces())
        for (size_t t = 1; t + 1 < face.loop.size(); ++t) {
            const Vector3 a = hull.vertices()[face.loop[0]];
            const Vector3 b = hull.vertices()[face.loop[t]];
            const Vector3 c = hull.vertices()[face.loop[t + 1]];
            const int steps = std::clamp(stepsAcross(longestSide(a, b, c), m_grid.edge()), 1, kMostFaceSteps);
            visitTriangle(a, b, c, steps, visit);
        }
    return deepest;
}

// Насколько часть далека от выпуклой; единица — на пределе: большее из «выступ в пустоту к допуску» и «лишний объём к
// его бюджету».
Real Decomposer::concavityOf(const ConvexHull& hull, Real solidVolume, Real notchDepth) const {
    const Real budget = std::max(m_limits.concavity * m_solidVolume, kLeastVolume);
    return std::max(notchDepth / m_gapTolerance, (volumeOf(hull) - solidVolume) / budget);
}

Decomposer::Region Decomposer::regionOf(Voxels voxels, int cutsBefore) {
    Region region;
    if (const std::optional<ConvexHull> hull = hullOf(m_grid.outerCorners(voxels))) {
        region.notch = deepestNotch(*hull);
        region.concavity = concavityOf(*hull, m_grid.solidVolumeOf(voxels), region.notch.depth);
    }
    region.voxels = std::move(voxels);
    region.cutsBefore = cutsBefore;
    return region;
}

// Области режутся начиная с самой невыпуклой; готова та, чья невыпуклость не больше единицы. Когда бюджет частей
// кончается, целыми остаются самые выпуклые.
std::vector<Voxels> Decomposer::cutIntoRegions() {
    std::vector<Voxels> ready;
    std::vector<Region> open;
    open.push_back(regionOf(m_grid.occupied(), 0));

    while (!open.empty()) {
        const auto worst = std::max_element(open.begin(), open.end(),
                                            [](const Region& a, const Region& b) { return a.concavity < b.concavity; });
        Region region = std::move(*worst);
        open.erase(worst);

        const bool budgetLeft = int(ready.size() + open.size()) + 2 <= m_limits.maxParts * 2;
        const std::optional<Cut> cut = budgetLeft ? cutOf(region) : std::nullopt;
        if (!cut) {
            ready.push_back(std::move(region.voxels));
            continue;
        }
        Halves halves = divided(region.voxels, *cut);
        open.push_back(regionOf(std::move(halves.below), region.cutsBefore + 1));
        open.push_back(regionOf(std::move(halves.above), region.cutsBefore + 1));
    }
    return ready;
}

std::optional<Cut> Decomposer::cutOf(const Region& region) {
    const bool isConvexEnough = region.concavity <= 1;
    if (isConvexEnough || region.cutsBefore >= m_limits.maxDepth || region.voxels.size() < kIndivisibleRegion)
        return std::nullopt;

    if (region.notch.depth > m_gapTolerance)
        if (const std::optional<Cut> cut = cutThroughNotch(region)) return cut;
    return emptiestCut(region.voxels);
}

// Разрез через выемку — вдоль той оси, при которой обе половины выходят ближе всего к выпуклым.
std::optional<Cut> Decomposer::cutThroughNotch(const Region& region) {
    std::optional<Cut> best;
    Real least = kFar;
    const Voxel notch = m_grid.nearestCorner(region.notch.at);
    for (int axis = 0; axis < 3; ++axis) {
        const Cut cut{axis, notch.along(axis)};
        Halves halves = divided(region.voxels, cut);
        if (halves.below.empty() || halves.above.empty()) continue;

        const Real concavity = regionOf(std::move(halves.below), 0).concavity +
                               regionOf(std::move(halves.above), 0).concavity;
        if (concavity < least) {
            least = concavity;
            best = cut;
        }
    }
    return best;
}

// Точки для оболочки каждой области: точки настоящей поверхности с шагом в полвокселя, попавшие в неё, и углы её
// вокселей на разрезах. Угол на разрезе — тот, вокруг которого тело со всех сторон: иначе углы у внутренней кромки дна
// чашки торчали бы в её полость на воксель.
std::vector<Points> Decomposer::fitToSurface(const std::vector<Voxels>& regions) const {
    std::vector<int> owners(m_grid.size(), -1); // воксель → область
    for (size_t r = 0; r < regions.size(); ++r)
        for (const Voxel& voxel : regions[r]) owners[m_grid.index(voxel)] = int(r);

    std::vector<Points> points(regions.size());
    for (const std::array<int, 3>& triangle : m_solid.triangles) {
        const Vector3 a = m_solid.vertices[triangle[0]];
        const Vector3 b = m_solid.vertices[triangle[1]];
        const Vector3 c = m_solid.vertices[triangle[2]];
        const int steps = std::max(1, stepsAcross(longestSide(a, b, c), m_grid.edge() / 2));
        visitTriangle(a, b, c, steps, [&](Vector3 point) {
            const int owner = ownerOf(point, owners);
            if (owner >= 0) points[owner].push_back(point);
        });
    }

    for (size_t r = 0; r < regions.size(); ++r) {
        const Points corners = m_grid.innerCorners(regions[r]);
        points[r].insert(points[r].end(), corners.begin(), corners.end());
    }
    return points;
}

// Область, которой принадлежит воксель под точкой, а если он пуст — ближайший из соседних с хозяином; −1 — таких нет.
int Decomposer::ownerOf(Vector3 point, const std::vector<int>& owners) const {
    const Voxel home = m_grid.voxelAt(point);
    if (owners[m_grid.index(home)] >= 0) return owners[m_grid.index(home)];

    int owner = -1;
    Real nearest = kFar;
    for (int k = -1; k <= 1; ++k)
        for (int j = -1; j <= 1; ++j)
            for (int i = -1; i <= 1; ++i) {
                const Voxel neighbour = home + Voxel{i, j, k};
                if (!m_grid.contains(neighbour) || owners[m_grid.index(neighbour)] < 0) continue;
                const Real distance = (m_grid.centre(neighbour) - point).lengthSquare();
                if (distance < nearest) {
                    nearest = distance;
                    owner = owners[m_grid.index(neighbour)];
                }
            }
    return owner;
}

std::optional<ConvexHull> hullOfBoth(const Points& a, const Points& b) {
    Points both = a;
    both.insert(both.end(), b.begin(), b.end());
    return hullOf(both);
}

// Невыпуклость двух частей вместе; kFar — они не соседи или общей оболочки нет.
Real Decomposer::concavityOfUnion(const Part& a, const Part& b) const {
    const Bounds boundsA = boundsOf(a.points);
    const Bounds boundsB = boundsOf(b.points);
    const Real reach = m_grid.edge();
    const auto isApart = [&](Real lowA, Real highA, Real lowB, Real highB) {
        return lowA - reach > highB || lowB > highA + reach;
    };
    if (isApart(boundsA.lower.x, boundsA.upper.x, boundsB.lower.x, boundsB.upper.x) ||
        isApart(boundsA.lower.y, boundsA.upper.y, boundsB.lower.y, boundsB.upper.y) ||
        isApart(boundsA.lower.z, boundsA.upper.z, boundsB.lower.z, boundsB.upper.z))
        return kFar;

    const std::optional<ConvexHull> hull = hullOfBoth(a.points, b.points);
    return hull ? concavityOf(*hull, a.solidVolume + b.solidVolume, deepestNotch(*hull).depth) : kFar;
}

// Каждый раз сливается пара соседей, которая вместе ближе всего к выпуклой, — пока она в допуске, а сверх предела
// числа частей — какой бы она ни была.
void Decomposer::mergeNeighbours(std::vector<Part>& parts) const {
    const size_t count = parts.size();
    std::vector<char> isMerged(count, 0);
    std::vector<Real> concavity(count * count, kFar); // пары first < second
    const auto measure = [&](size_t first, size_t second) {
        concavity[first * count + second] = concavityOfUnion(parts[first], parts[second]);
    };
    for (size_t first = 0; first < count; ++first)
        for (size_t second = first + 1; second < count; ++second) measure(first, second);

    for (size_t left = count;; --left) {
        size_t keep = 0, gone = 0;
        Real least = kFar;
        for (size_t first = 0; first < count; ++first)
            for (size_t second = first + 1; second < count; ++second) {
                if (isMerged[first] || isMerged[second] || !(concavity[first * count + second] < least)) continue;
                least = concavity[first * count + second];
                keep = first;
                gone = second;
            }
        const bool isTooMany = int(left) > m_limits.maxParts;
        if (least == kFar || (!isTooMany && least > 1)) break;

        Part& merged = parts[keep];
        merged.hull = *hullOfBoth(merged.points, parts[gone].points);
        merged.solidVolume += parts[gone].solidVolume;
        merged.points = merged.hull.vertices();
        isMerged[gone] = 1;
        for (size_t other = 0; other < count; ++other)
            if (other != keep && !isMerged[other]) measure(std::min(keep, other), std::max(keep, other));
    }

    std::vector<Part> kept;
    for (size_t p = 0; p < count; ++p)
        if (!isMerged[p]) kept.push_back(std::move(parts[p]));
    parts = std::move(kept);
}

} // namespace

std::vector<Points> convexParts(const TriangleMesh& solid, const DecompositionLimits& limits) {
    return Decomposer(solid, limits).run();
}

} // namespace kp
