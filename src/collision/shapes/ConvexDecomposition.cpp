#include <collision/shapes/ConvexDecomposition.h>

#include <collision/shapes/ConvexHull.h>

#include <algorithm>
#include <limits>
#include <optional>
#include <stdexcept>

namespace kp {
namespace {

constexpr Real kFar = std::numeric_limits<Real>::infinity();
constexpr Real kLeastVolume = Real(1e-30); // м³: делитель не должен быть нулём

struct Cell {
    int i, j, k;
    int along(int axis) const { return axis == 0 ? i : axis == 1 ? j : k; }
};

// Оболочка облака точек, если оно не плоское.
std::optional<ConvexHull> hullOf(const std::vector<Vector3>& points) {
    if (points.size() < 4) return std::nullopt;
    try {
        return ConvexHull::fromPoints(points);
    } catch (const std::invalid_argument&) {
        return std::nullopt;
    }
}

Real volumeOf(const ConvexHull& hull) {
    Real volume = 0;
    for (const ConvexHull::Face& face : hull.faces())
        for (size_t i = 1; i + 1 < face.loop.size(); ++i)
            volume += hull.vertices()[face.loop[0]].dot(
                          hull.vertices()[face.loop[i]].cross(hull.vertices()[face.loop[i + 1]])) /
                      6;
    return volume;
}

// Число шагов длины step, которыми покрывается длина: наименьшее целое не меньше length / step.
int stepsAcross(Real length, Real step) {
    const int whole = int(length / step);
    return whole * step < length ? whole + 1 : whole;
}

// Не больше limit вершин оболочки. Оболочка растёт от крайних точек по четырнадцати направлениям;
// каждый раз добавляется вершина, дальше всех выступающая за нынешнюю оболочку, — так при любом
// числе вершин ошибка наименьшая из достижимых жадным выбором.
std::vector<Vector3> trimmed(const ConvexHull& hull, int limit) {
    const std::vector<Vector3>& all = hull.vertices();
    if (int(all.size()) <= limit) return all;
    std::vector<int> chosen;
    for (int d = 0; d < 14; ++d) {
        const Vector3 direction = d < 6 ? Vector3{Real(d == 0) - Real(d == 1), Real(d == 2) - Real(d == 3),
                                                  Real(d == 4) - Real(d == 5)}
                                        : Vector3{d & 1 ? Real(1) : Real(-1), d & 2 ? Real(1) : Real(-1),
                                                  d & 4 ? Real(1) : Real(-1)};
        int best = 0;
        for (int v = 1; v < int(all.size()); ++v)
            if (direction.dot(all[v]) > direction.dot(all[best])) best = v;
        if (std::find(chosen.begin(), chosen.end(), best) == chosen.end()) chosen.push_back(best);
    }
    const auto points = [&] {
        std::vector<Vector3> cloud;
        for (int v : chosen) cloud.push_back(all[v]);
        return cloud;
    };
    while (int(chosen.size()) < limit) {
        const std::optional<ConvexHull> current = hullOf(points());
        if (!current) return all;
        int farthest = -1;
        Real reach = 0;
        for (int v = 0; v < int(all.size()); ++v) {
            Real outside = -kFar;
            for (const ConvexHull::Face& face : current->faces())
                outside = std::max(outside, face.normal.dot(all[v]) - face.offset);
            if (outside > reach) {
                reach = outside;
                farthest = v;
            }
        }
        if (farthest < 0) break;
        chosen.push_back(farthest);
    }
    return points();
}

class Decomposer {
public:
    Decomposer(const TriangleMesh& solid, const DecompositionLimits& limits) : m_solid(solid), m_limits(limits) {}
    std::vector<std::vector<Vector3>> run();

private:
    // Область вокселей, которую, возможно, ещё предстоит резать, и насколько она далека от выпуклой.
    struct Region {
        std::vector<Cell> cells;
        Real score = 0; // единица — на пределе допуска
        int depth = 0;
        Vector3 notch; // точка оболочки, глубже всех ушедшая в пустоту
        bool notched = false;
    };
    // Насколько оболочка выступает в пустоту и где глубже всего.
    struct Gap {
        Real depth = 0;
        Vector3 at;
    };
    struct Part {
        std::vector<Vector3> points;
        Real solidVolume = 0;
        ConvexHull hull;
    };

    bool voxelize();
    void fillColumn(int j, int k, std::vector<Real>& crossings);
    void distanceField();
    std::vector<Vector3> corners(const std::vector<Cell>& cells);
    Gap gapOf(const ConvexHull& hull) const;
    Real scoreOf(const ConvexHull& hull, Real solidVolume, const Gap& gap) const;
    Real scoreOf(const std::vector<Cell>& cells);
    Region region(std::vector<Cell> cells, int depth);
    bool cutThroughNotch(const Region& region, int& axis, int& cut);
    bool emptiestCut(const std::vector<Cell>& cells, int& axis, int& cut) const;
    void split();
    int ownerOf(Vector3 point) const;
    std::vector<std::vector<Vector3>> fitToSurface() const;
    void merge(std::vector<Part>& parts) const;
    std::optional<ConvexHull> mergedHull(const Part& a, const Part& b) const;
    Real mergeScore(const Part& a, const Part& b) const;

    size_t index(int i, int j, int k) const {
        return size_t(i) + size_t(m_nx) * (size_t(j) + size_t(m_ny) * size_t(k));
    }
    bool inside(int i, int j, int k) const { return i >= 0 && j >= 0 && k >= 0 && i < m_nx && j < m_ny && k < m_nz; }
    Vector3 corner(int i, int j, int k) const { return m_low + m_h * Vector3{Real(i), Real(j), Real(k)}; }
    Real volumeOf(const std::vector<Cell>& cells) const { return Real(cells.size()) * m_h * m_h * m_h; }
    Real solidVolumeOf(const std::vector<Cell>& cells) const;

    const TriangleMesh& m_solid;
    const DecompositionLimits& m_limits;
    Vector3 m_low; // угол сетки вокселей
    Real m_h = 0;  // ребро вокселя, м
    int m_nx = 0, m_ny = 0, m_nz = 0;
    std::vector<char> m_occupied;
    std::vector<Real> m_empty; // квадрат расстояния от центра вокселя до ближайшего занятого, в вокселях
    std::vector<Cell> m_all;   // занятые воксели
    Real m_totalVolume = 0;
    Real m_gapTolerance = 0;  // м
    std::vector<int> m_stamp; // corners: метки принадлежности вокселя нынешнему набору
    std::vector<int> m_cornerStamp;
    int m_stampId = 0;
    std::vector<std::vector<Cell>> m_leaves; // почти выпуклые области
    std::vector<int> m_owner;                // воксель -> область
};

// Сетка вокселей: resolution ячеек вдоль наибольшего размера. Воксель занят, если его центр
// внутри тела. Внутри ли точка — решает чётность числа пересечений луча вдоль x с поверхностью:
// для каждого столбика (j, k) находятся все пересечения его оси с треугольниками, и воксели
// между нечётным и чётным пересечениями — внутри. Попадание луча в треугольник проверяется в
// проекции правилом «чёт-нечет» с полуоткрытыми отрезками: точка на общем ребре двух
// треугольников засчитывается ровно одному из них.
// Столбик вокселей (j, k) вдоль x: пересечения его оси с поверхностью тела и воксели между
// нечётным и чётным пересечениями. crossings — рабочий массив.
void Decomposer::fillColumn(int j, int k, std::vector<Real>& crossings) {
    const Real y = m_low.y + (j + Real(0.5)) * m_h;
    const Real z = m_low.z + (k + Real(0.5)) * m_h;
    crossings.clear();
    for (const std::array<int, 3>& t : m_solid.triangles) {
        const Vector3 p[3] = {m_solid.vertices[t[0]], m_solid.vertices[t[1]], m_solid.vertices[t[2]]};
        bool hit = false;
        for (int e = 0; e < 3; ++e) {
            const Vector3 a = p[e];
            const Vector3 b = p[(e + 1) % 3];
            if ((a.z > z) != (b.z > z) && y < a.y + (b.y - a.y) * (z - a.z) / (b.z - a.z)) hit = !hit;
        }
        const Vector3 normal = (p[1] - p[0]).cross(p[2] - p[0]);
        if (hit && normal.x != 0)
            crossings.push_back(p[0].x - (normal.y * (y - p[0].y) + normal.z * (z - p[0].z)) / normal.x);
    }
    std::sort(crossings.begin(), crossings.end());
    for (size_t c = 0; c + 1 < crossings.size(); c += 2)
        for (int i = 0; i < m_nx; ++i) {
            const Real x = m_low.x + (i + Real(0.5)) * m_h;
            if (x > crossings[c] && x < crossings[c + 1]) m_occupied[index(i, j, k)] = 1;
        }
}

bool Decomposer::voxelize() {
    if (m_solid.vertices.empty() || m_solid.triangles.empty()) return false;
    Vector3 high = m_low = m_solid.vertices[0];
    for (Vector3 v : m_solid.vertices) {
        m_low = {std::min(m_low.x, v.x), std::min(m_low.y, v.y), std::min(m_low.z, v.z)};
        high = {std::max(high.x, v.x), std::max(high.y, v.y), std::max(high.z, v.z)};
    }
    const Vector3 extent = high - m_low;
    const Real largest = std::max({extent.x, extent.y, extent.z});
    if (largest <= 0) return false;
    m_h = largest / Real(std::max(m_limits.resolution, 4));
    m_nx = std::max(1, stepsAcross(extent.x, m_h));
    m_ny = std::max(1, stepsAcross(extent.y, m_h));
    m_nz = std::max(1, stepsAcross(extent.z, m_h));
    m_occupied.assign(size_t(m_nx) * size_t(m_ny) * size_t(m_nz), 0);

    std::vector<Real> crossings;
    for (int k = 0; k < m_nz; ++k)
        for (int j = 0; j < m_ny; ++j) fillColumn(j, k, crossings);
    for (int k = 0; k < m_nz; ++k)
        for (int j = 0; j < m_ny; ++j)
            for (int i = 0; i < m_nx; ++i)
                if (m_occupied[index(i, j, k)]) m_all.push_back({i, j, k});
    if (m_all.empty()) return false;
    m_totalVolume = volumeOf(m_all);
    m_gapTolerance = std::max(m_limits.gap * extent.length(), m_h); // мельче вокселя сетка не различает
    m_stamp.assign(m_occupied.size(), 0);
    m_cornerStamp.assign(size_t(m_nx + 1) * size_t(m_ny + 1) * size_t(m_nz + 1), 0);
    distanceField();
    return true;
}

// Квадрат расстояния, в вокселях, от центра каждого вокселя до центра ближайшего занятого: точное
// евклидово преобразование расстояний — вдоль каждой прямой берётся нижняя огибающая парабол
// (q − v)² + f(v), прямые идут вдоль x, затем y, затем z. Felzenszwalb, Huttenlocher, «Distance
// transforms of sampled functions», Theory of Computing 8(19), 2012.
void Decomposer::distanceField() {
    constexpr Real big = Real(1e30);
    std::vector<Real> f, bound;
    std::vector<int> vertex;
    const auto line = [&](size_t first, size_t stride, int n) {
        f.resize(size_t(n));
        vertex.resize(size_t(n));
        bound.resize(size_t(n) + 1);
        for (int q = 0; q < n; ++q) f[q] = m_empty[first + stride * size_t(q)];
        const auto meet = [&](int q, int r) {
            return ((f[q] + Real(q) * q) - (f[r] + Real(r) * r)) / (2 * Real(q - r));
        };
        int k = 0;
        vertex[0] = 0;
        bound[0] = -big;
        bound[1] = big;
        for (int q = 1; q < n; ++q) {
            Real s = meet(q, vertex[k]);
            while (k > 0 && s <= bound[k]) s = meet(q, vertex[--k]);
            ++k;
            vertex[k] = q;
            bound[k] = s;
            bound[size_t(k) + 1] = big;
        }
        k = 0;
        for (int q = 0; q < n; ++q) {
            while (bound[size_t(k) + 1] < q) ++k;
            const Real apart = Real(q - vertex[k]);
            m_empty[first + stride * size_t(q)] = std::min(apart * apart + f[vertex[k]], big);
        }
    };
    m_empty.resize(m_occupied.size());
    for (size_t c = 0; c < m_occupied.size(); ++c) m_empty[c] = m_occupied[c] ? Real(0) : big;
    for (int k = 0; k < m_nz; ++k)
        for (int j = 0; j < m_ny; ++j) line(index(0, j, k), 1, m_nx);
    for (int k = 0; k < m_nz; ++k)
        for (int i = 0; i < m_nx; ++i) line(index(i, 0, k), size_t(m_nx), m_ny);
    for (int j = 0; j < m_ny; ++j)
        for (int i = 0; i < m_nx; ++i) line(index(i, j, 0), size_t(m_nx) * size_t(m_ny), m_nz);
}

// Углы вокселей набора, которые могут оказаться вершинами его оболочки: углы вокселей, у
// которых хоть одна грань открыта внутри набора. Общий угол соседних вокселей выдаётся один раз.
std::vector<Vector3> Decomposer::corners(const std::vector<Cell>& cells) {
    ++m_stampId;
    for (const Cell& c : cells) m_stamp[index(c.i, c.j, c.k)] = m_stampId;
    const auto member = [&](int i, int j, int k) { return inside(i, j, k) && m_stamp[index(i, j, k)] == m_stampId; };
    std::vector<Vector3> points;
    for (const Cell& c : cells) {
        if (member(c.i + 1, c.j, c.k) && member(c.i - 1, c.j, c.k) && member(c.i, c.j + 1, c.k) &&
            member(c.i, c.j - 1, c.k) && member(c.i, c.j, c.k + 1) && member(c.i, c.j, c.k - 1))
            continue;
        for (int n = 0; n < 8; ++n) {
            const int i = c.i + (n & 1);
            const int j = c.j + ((n >> 1) & 1);
            const int k = c.k + ((n >> 2) & 1);
            int& seen = m_cornerStamp[size_t(i) + size_t(m_nx + 1) * (size_t(j) + size_t(m_ny + 1) * size_t(k))];
            if (seen == m_stampId) continue;
            seen = m_stampId;
            points.push_back(corner(i, j, k));
        }
    }
    return points;
}

// Насколько оболочка выступает в пустоту: наибольшее расстояние от её поверхности до тела. Это то,
// что чувствует другое тело: оболочка может добавить много объёма тонким слоем, которого не
// коснуться, или мало — хордой поперёк отверстия кольца, на которой повиснет звено цепи.
// Поверхность оболочки просматривается с шагом в воксель; ближе половины диагонали вокселя к телу
// — значит, касается его.
Decomposer::Gap Decomposer::gapOf(const ConvexHull& hull) const {
    Gap worst;
    const auto visit = [&](Vector3 x) {
        const Vector3 g = (1 / m_h) * (x - m_low);
        const int i = std::clamp(int(g.x), 0, m_nx - 1);
        const int j = std::clamp(int(g.y), 0, m_ny - 1);
        const int k = std::clamp(int(g.z), 0, m_nz - 1);
        const Real depth = sqrt(m_empty[index(i, j, k)]) * m_h - Real(0.87) * m_h;
        if (depth > worst.depth) worst = {depth, x};
    };
    for (const ConvexHull::Face& face : hull.faces()) {
        for (size_t t = 1; t + 1 < face.loop.size(); ++t) {
            const Vector3 a = hull.vertices()[face.loop[0]];
            const Vector3 b = hull.vertices()[face.loop[t]];
            const Vector3 c = hull.vertices()[face.loop[t + 1]];
            const Real longest = std::max({(b - a).length(), (c - a).length(), (c - b).length()});
            const int n = std::clamp(stepsAcross(longest, m_h), 1, 16);
            for (int u = 0; u <= n; ++u)
                for (int w = 0; u + w <= n; ++w) visit(a + (Real(u) / n) * (b - a) + (Real(w) / n) * (c - a));
        }
    }
    return worst;
}

// Объём тела в области вокселей, с которым сравнивается объём её оболочки. Наклонная поверхность
// в вокселях — лесенка, и оболочка, натянутая на углы ступенек, больше самих вокселей, даже когда
// тело выпукло: повёрнутый брусок из-за этого резался на пять частей. На каждую открытую грань
// вокселя оболочка добавляет не больше половины его объёма, и эта доля прощается.
Real Decomposer::solidVolumeOf(const std::vector<Cell>& cells) const {
    size_t open = 0;
    for (const Cell& c : cells)
        for (int n = 0; n < 6; ++n) {
            const int i = c.i + (n == 0) - (n == 1);
            const int j = c.j + (n == 2) - (n == 3);
            const int k = c.k + (n == 4) - (n == 5);
            open += !inside(i, j, k) || !m_occupied[index(i, j, k)];
        }
    return volumeOf(cells) + Real(open) * m_h * m_h * m_h / 2;
}

// Насколько часть далека от выпуклой; единица — на пределе: большее из «выступ в пустоту к
// допуску» и «лишний объём к его бюджету».
Real Decomposer::scoreOf(const ConvexHull& hull, Real solidVolume, const Gap& gap) const {
    const Real budget = std::max(m_limits.concavity * m_totalVolume, kLeastVolume);
    return std::max(gap.depth / m_gapTolerance, (kp::volumeOf(hull) - solidVolume) / budget);
}

Real Decomposer::scoreOf(const std::vector<Cell>& cells) {
    const std::optional<ConvexHull> hull = hullOf(corners(cells));
    return hull ? scoreOf(*hull, solidVolumeOf(cells), gapOf(*hull)) : Real(0);
}

Decomposer::Region Decomposer::region(std::vector<Cell> cells, int depth) {
    Region result;
    if (const std::optional<ConvexHull> hull = hullOf(corners(cells))) {
        const Gap gap = gapOf(*hull);
        result.score = scoreOf(*hull, solidVolumeOf(cells), gap);
        result.notch = gap.at;
        result.notched = gap.depth > m_gapTolerance;
    }
    result.cells = std::move(cells);
    result.depth = depth;
    return result;
}

// Разрез области, выступающей в пустоту, — через её выемку, вдоль той оси, при которой обе
// половины выходят ближе всего к выпуклым.
bool Decomposer::cutThroughNotch(const Region& region, int& axis, int& cut) {
    axis = -1;
    Real least = kFar;
    const Vector3 g = (1 / m_h) * (region.notch - m_low);
    for (int candidate = 0; candidate < 3; ++candidate) {
        const int at = int((candidate == 0 ? g.x : candidate == 1 ? g.y : g.z) + Real(0.5));
        std::vector<Cell> lower, upper;
        for (const Cell& c : region.cells) (c.along(candidate) < at ? lower : upper).push_back(c);
        if (lower.empty() || upper.empty()) continue;
        const Real cost = scoreOf(lower) + scoreOf(upper);
        if (cost < least) {
            least = cost;
            axis = candidate;
            cut = at;
        }
    }
    return axis >= 0;
}

// Разрез вдоль осей, после которого в брусках, охватывающих половины, меньше всего пустоты.
bool Decomposer::emptiestCut(const std::vector<Cell>& cells, int& axis, int& cut) const {
    axis = -1;
    Real least = kFar;
    for (int candidate = 0; candidate < 3; ++candidate) {
        int low = cells[0].along(candidate);
        int high = low;
        for (const Cell& c : cells) {
            low = std::min(low, c.along(candidate));
            high = std::max(high, c.along(candidate));
        }
        for (int at = low + 1; at <= high; ++at) {
            int lowest[2][3] = {};
            int highest[2][3] = {};
            int count[2] = {0, 0};
            for (const Cell& c : cells) {
                const int side = c.along(candidate) < at ? 0 : 1;
                for (int d = 0; d < 3; ++d) {
                    lowest[side][d] = count[side] ? std::min(lowest[side][d], c.along(d)) : c.along(d);
                    highest[side][d] = count[side] ? std::max(highest[side][d], c.along(d)) : c.along(d);
                }
                ++count[side];
            }
            if (!count[0] || !count[1]) continue;
            Real cost = 0;
            for (int side = 0; side < 2; ++side) {
                Real box = 1;
                for (int d = 0; d < 3; ++d) box *= Real(highest[side][d] - lowest[side][d] + 1);
                cost += box - Real(count[side]);
            }
            if (cost < least) {
                least = cost;
                axis = candidate;
                cut = at;
            }
        }
    }
    return axis >= 0;
}

// Области режутся начиная с самой невыпуклой; область готова, когда её мера не больше единицы.
// Когда бюджет частей кончается, целыми остаются самые выпуклые области.
void Decomposer::split() {
    std::vector<Region> open;
    open.push_back(region(m_all, 0));
    while (!open.empty()) {
        size_t worst = 0;
        for (size_t q = 1; q < open.size(); ++q)
            if (open[q].score > open[worst].score) worst = q;
        Region r = std::move(open[worst]);
        open.erase(open.begin() + std::ptrdiff_t(worst));
        const bool budgetLeft = int(m_leaves.size() + open.size()) + 2 <= m_limits.maxParts * 2;
        int axis = -1, cut = 0;
        const bool divisible = r.score > 1 && budgetLeft && r.depth < m_limits.maxDepth && r.cells.size() >= 8 &&
                               ((r.notched && cutThroughNotch(r, axis, cut)) || emptiestCut(r.cells, axis, cut));
        if (!divisible) {
            m_leaves.push_back(std::move(r.cells));
            continue;
        }
        std::vector<Cell> lower, upper;
        for (const Cell& c : r.cells) (c.along(axis) < cut ? lower : upper).push_back(c);
        open.push_back(region(std::move(lower), r.depth + 1));
        open.push_back(region(std::move(upper), r.depth + 1));
    }
}

// Область, которой принадлежит воксель под точкой, или ближайший соседний воксель с хозяином.
int Decomposer::ownerOf(Vector3 point) const {
    const Vector3 g = (1 / m_h) * (point - m_low);
    const int i = std::clamp(int(g.x), 0, m_nx - 1);
    const int j = std::clamp(int(g.y), 0, m_ny - 1);
    const int k = std::clamp(int(g.z), 0, m_nz - 1);
    if (m_owner[index(i, j, k)] >= 0) return m_owner[index(i, j, k)];
    int best = -1;
    Real nearest = kFar;
    for (int dk = -1; dk <= 1; ++dk)
        for (int dj = -1; dj <= 1; ++dj)
            for (int di = -1; di <= 1; ++di) {
                if (!inside(i + di, j + dj, k + dk) || m_owner[index(i + di, j + dj, k + dk)] < 0) continue;
                const Vector3 apart = corner(i + di, j + dj, k + dk) + Real(0.5) * Vector3{m_h, m_h, m_h} - point;
                if (apart.dot(apart) < nearest) {
                    nearest = apart.dot(apart);
                    best = m_owner[index(i + di, j + dj, k + dk)];
                }
            }
    return best;
}

// Подгонка к настоящей поверхности: точки для оболочки части — точки исходной поверхности в её
// области (с шагом в полвокселя) и углы её вокселей на разрезах. Угол на разрезе — тот, вокруг
// которого заняты все восемь вокселей: иначе углы у внутренней кромки дна чашки торчали бы в её
// полость на воксель.
std::vector<std::vector<Vector3>> Decomposer::fitToSurface() const {
    std::vector<std::vector<Vector3>> points(m_leaves.size());
    for (const std::array<int, 3>& t : m_solid.triangles) {
        const Vector3 a = m_solid.vertices[t[0]];
        const Vector3 b = m_solid.vertices[t[1]];
        const Vector3 c = m_solid.vertices[t[2]];
        const Real longest = std::max({(b - a).length(), (c - a).length(), (c - b).length()});
        const int n = std::max(1, stepsAcross(longest, m_h / 2));
        for (int u = 0; u <= n; ++u)
            for (int w = 0; u + w <= n; ++w) {
                const Vector3 x = a + (Real(u) / n) * (b - a) + (Real(w) / n) * (c - a);
                const int owner = ownerOf(x);
                if (owner >= 0) points[owner].push_back(x);
            }
    }
    const auto solidCorner = [&](int i, int j, int k) {
        for (int n = 0; n < 8; ++n)
            if (!inside(i - (n & 1), j - ((n >> 1) & 1), k - ((n >> 2) & 1)) ||
                !m_occupied[index(i - (n & 1), j - ((n >> 1) & 1), k - ((n >> 2) & 1))])
                return false;
        return true;
    };
    for (size_t leaf = 0; leaf < m_leaves.size(); ++leaf)
        for (const Cell& c : m_leaves[leaf])
            for (int n = 0; n < 8; ++n) {
                const int i = c.i + (n & 1);
                const int j = c.j + ((n >> 1) & 1);
                const int k = c.k + ((n >> 2) & 1);
                if (solidCorner(i, j, k)) points[leaf].push_back(corner(i, j, k));
            }
    return points;
}

// Наименьший набор: жадно сливается пара соседей, слитая оболочка которых ближе всего к выпуклой,
// — пока она в допуске, а сверх предела числа частей — какой бы она ни была.
// Оболочка двух частей вместе.
std::optional<ConvexHull> Decomposer::mergedHull(const Part& a, const Part& b) const {
    std::vector<Vector3> both = a.points;
    both.insert(both.end(), b.points.begin(), b.points.end());
    return hullOf(both);
}

// Цена слияния двух частей (scoreOf); kFar — не соседи или общей оболочки нет.
Real Decomposer::mergeScore(const Part& a, const Part& b) const {
    const auto boundsOf = [](const Part& part, Vector3& low, Vector3& high) {
        low = high = part.points[0];
        for (Vector3 p : part.points) {
            low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
            high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
        }
    };
    Vector3 lowI, highI, lowJ, highJ;
    boundsOf(a, lowI, highI);
    boundsOf(b, lowJ, highJ);
    // Только соседи: бруски частей, раздвинутые на воксель, пересекаются.
    if (lowI.x - m_h > highJ.x || lowJ.x > highI.x + m_h || lowI.y - m_h > highJ.y || lowJ.y > highI.y + m_h ||
        lowI.z - m_h > highJ.z || lowJ.z > highI.z + m_h)
        return kFar;
    const std::optional<ConvexHull> hull = mergedHull(a, b);
    return hull ? scoreOf(*hull, a.solidVolume + b.solidVolume, gapOf(*hull)) : kFar;
}

void Decomposer::merge(std::vector<Part>& parts) const {
    const int n = int(parts.size());
    const auto merged = [&](int i, int j) { return mergedHull(parts[i], parts[j]); };
    const auto pairScore = [&](int i, int j) { return mergeScore(parts[i], parts[j]); };
    std::vector<Real> score(size_t(n) * size_t(n), kFar);
    std::vector<char> alive(size_t(n), 1);
    for (int i = 0; i < n; ++i)
        for (int j = i + 1; j < n; ++j) score[size_t(i) * size_t(n) + size_t(j)] = pairScore(i, j);
    for (int count = n;; --count) {
        int bi = -1, bj = -1;
        for (int i = 0; i < n; ++i)
            for (int j = i + 1; j < n; ++j)
                if (alive[i] && alive[j] &&
                    (bi < 0 || score[size_t(i) * size_t(n) + size_t(j)] < score[size_t(bi) * size_t(n) + size_t(bj)])) {
                    bi = i;
                    bj = j;
                }
        if (bi < 0) break;
        const Real best = score[size_t(bi) * size_t(n) + size_t(bj)];
        if (best == kFar || (count <= m_limits.maxParts && best > 1)) break;
        parts[bi].hull = *merged(bi, bj);
        parts[bi].solidVolume += parts[bj].solidVolume;
        parts[bi].points = parts[bi].hull.vertices();
        alive[bj] = 0;
        for (int k = 0; k < n; ++k)
            if (k != bi && alive[k])
                score[size_t(std::min(bi, k)) * size_t(n) + size_t(std::max(bi, k))] = pairScore(std::min(bi, k),
                                                                                                 std::max(bi, k));
    }
    std::vector<Part> kept;
    for (int i = 0; i < n; ++i)
        if (alive[i]) kept.push_back(std::move(parts[i]));
    parts = std::move(kept);
}

std::vector<std::vector<Vector3>> Decomposer::run() {
    std::vector<std::vector<Vector3>> result;
    if (!voxelize()) return result;
    split();
    m_owner.assign(m_occupied.size(), -1);
    for (size_t leaf = 0; leaf < m_leaves.size(); ++leaf)
        for (const Cell& c : m_leaves[leaf]) m_owner[index(c.i, c.j, c.k)] = int(leaf);
    const std::vector<std::vector<Vector3>> points = fitToSurface();
    std::vector<Part> parts;
    for (size_t leaf = 0; leaf < m_leaves.size(); ++leaf) {
        const std::optional<ConvexHull> hull = hullOf(points[leaf]);
        if (!hull) continue;
        // Оболочка объединения — оболочка вершин оболочек, поэтому дальше нужны только вершины.
        parts.push_back({hull->vertices(), solidVolumeOf(m_leaves[leaf]), *hull});
    }
    merge(parts);
    for (const Part& part : parts) result.push_back(trimmed(part.hull, std::max(m_limits.maxHullVertices, 8)));
    return result;
}

} // namespace

std::vector<std::vector<Vector3>> convexParts(const TriangleMesh& solid, const DecompositionLimits& limits) {
    return Decomposer(solid, limits).run();
}

} // namespace kp
