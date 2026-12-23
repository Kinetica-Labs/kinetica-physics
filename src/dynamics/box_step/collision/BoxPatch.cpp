#include "BoxPatch.h"
#include "ReducePatch.h"
#include <collision/narrowphase/HullClip.h>

#include <algorithm>
#include <limits>

namespace kp::boxstep {
namespace {

// Номер вершины бруска — три бита: x, y, z; единица — положительная сторона. Грани — −x, +x, −y, +y, −z, +z, обходы — как у
// ConvexHull::box.
constexpr int kLoops[6][4] = {{0, 4, 6, 2}, {1, 3, 7, 5}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 2, 3, 1}, {4, 5, 7, 6}};
// Номер ребра по вершине с меньшим номером и оси, вдоль которой оно идёт (порядок рёбер ConvexHull).
constexpr int kEdges[8][3] = {{0, 1, 2}, {-1, 3, 4}, {5, -1, 6}, {-1, -1, 7}, {8, 9, -1}, {-1, 10, -1}, {11, -1, -1}, {-1, -1, -1}};
constexpr Real kEdgePreference = Real(0.005); // м, B3_LINEAR_SLOP: на столько ось пары рёбер лучше точки обрезки
constexpr Real kParallel = Real(1e-12);       // sin² угла между рёбрами: почти параллельные своей оси не дают
constexpr Real kOnEdge = Real(1e-6);          // доля полуширины: вершина ближе к границе опорной грани лежит на ней, а не режется — у ровно
                                              // стоящих кубов углы совпадают, и точки менялись бы каждый кадр от округления

Real part(Vector3 v, int k) { return k == 0 ? v.x : k == 1 ? v.y : v.z; }

// Пара в осях обоих тел: косинусы между осями и сдвиг центров.
struct Relation {
    Real cosine[3][3], size[3][3]; // [ось A][ось B] и её модуль
    Real shiftA[3], shiftB[3];     // от центра этого бруска к центру другого, м
    Real halfA[3], halfB[3];

    Relation(const PlacedPart& a, const PlacedPart& b) {
        const Vector3 shift = b.centre - a.centre;
        for (int i = 0; i < 3; ++i) {
            halfA[i] = part(a.half, i), halfB[i] = part(b.half, i);
            shiftA[i] = a.axes[i].dot(shift), shiftB[i] = -b.axes[i].dot(shift);
            for (int j = 0; j < 3; ++j) cosine[i][j] = a.axes[i].dot(b.axes[j]), size[i][j] = abs(cosine[i][j]);
        }
    }
    Real reachA(int j) const { return size[0][j] * halfA[0] + size[1][j] * halfA[1] + size[2][j] * halfA[2]; } // полуширина A вдоль оси j бруска B
    Real reachB(int i) const { return size[i][0] * halfB[0] + size[i][1] * halfB[1] + size[i][2] * halfB[2]; }
};

struct FaceAxis {
    int axis = 0;
    Real gap = 0, sign = 1; // sign — сторона грани: наружу, к другому бруску
};
// Лучшая грань; при равенстве в пределах tie — с меньшим номером.
template <class Gap> FaceAxis bestFace(const Real (&shift)[3], Real tie, const Gap& gap) {
    Real gaps[3], most = -std::numeric_limits<Real>::infinity();
    for (int k = 0; k < 3; ++k) gaps[k] = gap(k), most = std::max(most, gaps[k]);
    int k = 0;
    while (most - gaps[k] > tie) ++k;
    return {k, gaps[k], 2 * shift[k] > tie ? Real(1) : Real(-1)};
}

// Ось пары рёбер: ребро A вдоль оси i, ребро B вдоль оси j; normal — от A к B.
struct EdgeAxis {
    int i = -1, j = -1;
    Real gap = 0;
    Vector3 normal;
};
EdgeAxis bestEdges(const Relation& r, const PlacedPart& a, const PlacedPart& b, Real least, Real tie) {
    EdgeAxis best;
    best.gap = least;
    Real length = 1, side = 1;
    for (int i = 0; i < 3; ++i) {
        const int i1 = (i + 1) % 3, i2 = (i + 2) % 3;
        for (int j = 0; j < 3; ++j) {
            const Real square = 1 - r.cosine[i][j] * r.cosine[i][j];
            if (square <= kParallel) continue;
            const int j1 = (j + 1) % 3, j2 = (j + 2) % 3;
            const Real along = r.shiftA[i2] * r.cosine[i1][j] - r.shiftA[i1] * r.cosine[i2][j];
            const Real reach = r.halfA[i1] * r.size[i2][j] + r.halfA[i2] * r.size[i1][j] + r.halfB[j1] * r.size[i][j2] + r.halfB[j2] * r.size[i][j1];
            const Real sine = sqrt(square), gap = (abs(along) - reach) / sine;
            if (gap > best.gap + (best.i < 0 ? Real(0) : tie)) best.i = i, best.j = j, best.gap = gap, length = sine, side = along < 0 ? Real(-1) : Real(1);
        }
    }
    if (best.i >= 0) best.normal = (side / length) * a.axes[best.i].cross(b.axes[best.j]);
    return best;
}

// Вершина бруска, самая далёкая вдоль направления, и её место от центра бруска; ось skip не в счёт — берётся конец с меньшим номером.
int farthest(const PlacedPart& box, Vector3 direction, int skip, Vector3& at) {
    int vertex = 0;
    at = {};
    for (int k = 0; k < 3; ++k) {
        const bool up = k != skip && box.axes[k].dot(direction) > 0;
        vertex |= up << k, at += (up ? part(box.half, k) : -part(box.half, k)) * box.axes[k];
    }
    return vertex;
}

bool edgeContact(const PlacedPart& a, const PlacedPart& b, const EdgeAxis& axis, Contact& to) {
    Vector3 tailA, tailB, onA, onB;
    const int vertexA = farthest(a, axis.normal, axis.i, tailA), vertexB = farthest(b, -axis.normal, axis.j, tailB);
    tailB += b.centre - a.centre;
    if (!clip::closestWithinEdges(tailA, 2 * part(a.half, axis.i) * a.axes[axis.i], tailB, 2 * part(b.half, axis.j) * b.axes[axis.j], onA, onB)) return false;
    to.normal = narrow(axis.normal);
    addPoint(to, a, b, Real(0.5) * (onA + onB), axis.normal.dot(onB - onA),
             0xc0000000u | std::uint32_t(kEdges[vertexA][axis.i]) << 12 | std::uint32_t(kEdges[vertexB][axis.j]));
    return true;
}

struct Corner {
    Real at[3]; // в осях опорного бруска, м
    std::uint32_t id;
    int vertex;
};

// Грань другого бруска, обращённая к опорной, обрезается по её контуру (HullClip.h, clipAgainstFace) в осях опорного бруска: границы —
// плоскости at[m] = ±half[m].
class Clip {
public:
    template <class Cosine> Clip(const FaceAxis& face, const Real (&half)[3], const Real (&other)[3], const Real (&shift)[3], const Cosine& cosine) : m_axis(face.axis), m_sign(face.sign), m_half(half) {
        int facing = 0;
        for (int j = 1; j < 3; ++j)
            if (abs(cosine(m_axis, j)) > abs(cosine(m_axis, facing))) facing = j;
        const bool up = m_sign * cosine(m_axis, facing) < 0;
        for (int k = 0; k < 4; ++k) {
            Corner& to = m_points[0][k];
            to.vertex = kLoops[2 * facing + up][k], to.id = clip::vertexId(to.vertex);
            for (int m = 0; m < 3; ++m) {
                to.at[m] = shift[m];
                for (int j = 0; j < 3; ++j) to.at[m] += (to.vertex >> j & 1 ? other[j] : -other[j]) * cosine(m, j);
            }
        }
        const int(&loop)[4] = kLoops[2 * m_axis + (m_sign > 0)];
        for (int k = 0; k < 4 && m_count > 0; ++k) {
            const int shared = ~(loop[k] ^ loop[(k + 1) % 4]) & 7 & ~(1 << m_axis), side = shared >> 1; // бит оси → её номер
            cut(k, side, loop[k] & shared ? Real(1) : Real(-1));
        }
    }
    int count() const { return m_count; }
    const Corner& operator[](int i) const { return m_points[m_now][i]; }
    Real gap(const Corner& p) const { return m_sign * p.at[m_axis] - m_half[m_axis]; }

private:
    void cut(int edge, int side, Real sign) {
        const Corner* from = m_points[m_now];
        Real out[8], most = -1;
        for (int i = 0; i < m_count; ++i) out[i] = sign * from[i].at[side] - (1 + kOnEdge) * m_half[side], most = std::max(most, out[i]);
        if (most <= 0) return;
        Corner* to = m_points[1 - m_now];
        int kept = 0;
        for (int i = 0; i < m_count; ++i) {
            const int j = i + 1 == m_count ? 0 : i + 1;
            if (out[i] <= 0) to[kept++] = from[i];
            if (!((out[i] < 0 && out[j] > 0) || (out[i] > 0 && out[j] < 0))) continue;
            const Real t = out[i] / (out[i] - out[j]);
            Corner& p = to[kept++];
            for (int m = 0; m < 3; ++m) p.at[m] = from[i].at[m] + t * (from[j].at[m] - from[i].at[m]);
            p.at[side] = sign * m_half[side];
            p.id = clip::crossingId(edge, from[i].vertex, from[j].vertex), p.vertex = out[i] < 0 ? from[j].vertex : from[i].vertex;
        }
        m_count = kept, m_now = 1 - m_now;
    }

    int m_axis, m_count = 4, m_now = 0;
    Real m_sign;
    const Real (&m_half)[3];
    Corner m_points[2][8];
};

// Грань, по которой касаются: её брусок — опорный, у другого обрезается грань, обращённая к ней.
struct Side {
    FaceAxis face;
    bool onB = false;
    const PlacedPart &own, &other;
    Vector3 outward() const { return face.sign * own.axes[face.axis]; }
    Vector3 fromA() const { return onB ? own.centre - other.centre : Vector3{}; } // центр опорного бруска от центра A
    std::uint32_t mark() const { return onB ? 0x40000000u : 0; }
};

// Четыре точки обрезки из многих — прежние, а если каких-то уже нет, заново (ReducePatch.h).
PatchIndices chooseCorners(const Clip& clip, const Side& side, const Contact* before) {
    PatchIndices chosen{{0, 1, 2, 3}, clip.count()};
    if (clip.count() <= 4 || sameChoice(before, clip.count(), [&](int i) { return side.mark() | clip[i].id; }, chosen)) return chosen;
    StepArray<reduction::Vertex> points;
    points.reserve(size_t(clip.count()));
    for (int i = 0; i < clip.count(); ++i) {
        const Real gap = clip.gap(clip[i]);
        float middle[3] = {float(clip[i].at[0]), float(clip[i].at[1]), float(clip[i].at[2])};
        middle[side.face.axis] = float(clip[i].at[side.face.axis] - Real(0.5) * side.face.sign * gap);
        points.push_back({F3{middle[0], middle[1], middle[2]}, float(gap), i});
    }
    float normal[3] = {};
    normal[side.face.axis] = float(side.face.sign);
    return reduction::choose(points, F3{normal[0], normal[1], normal[2]});
}

void addCorners(const Clip& clip, const Side& side, const PlacedPart& a, const PlacedPart& b, const Contact* before, Contact& to) {
    const PatchIndices chosen = chooseCorners(clip, side, before);
    const Vector3 outward = side.outward(), centre = side.fromA(), *axes = side.own.axes;
    to.normal = narrow(side.onB ? -outward : outward);
    for (int k = 0; k < chosen.count; ++k) {
        const Corner& p = clip[chosen.ids[size_t(k)]];
        const Real gap = clip.gap(p);
        const Vector3 corner = centre + (p.at[0] * axes[0] + p.at[1] * axes[1] + p.at[2] * axes[2]);
        addPoint(to, a, b, corner - Real(0.5) * gap * outward, gap, side.mark() | p.id);
    }
}

// Обрезка пуста, а бруски вошли друг в друга: точка — самая глубокая вершина.
void addDeepest(const Side& side, const PlacedPart& a, const PlacedPart& b, Contact& to) {
    const Vector3 outward = side.outward();
    Vector3 corner;
    const int vertex = farthest(side.other, -outward, -1, corner);
    corner += side.other.centre - side.own.centre;
    const Real gap = outward.dot(corner) - part(side.own.half, side.face.axis);
    to.normal = narrow(side.onB ? -outward : outward);
    addPoint(to, a, b, side.fromA() + corner - Real(0.5) * gap * outward, gap, side.mark() | clip::vertexId(vertex));
}

} // namespace

bool collideBoxes(const PlacedPart& a, const PlacedPart& b, const Within& within, const Contact* before, Contact& to) {
    const Relation r(a, b);
    const Real margin = within.margin, tie = 64 * kEpsilon * (a.radius + b.radius + (b.centre - a.centre).length());
    const FaceAxis faceA = bestFace(r.shiftA, tie, [&](int i) { return abs(r.shiftA[i]) - r.halfA[i] - r.reachB(i); });
    if (within.excludes(faceA.gap, faceA.sign * a.axes[faceA.axis])) return false;
    const FaceAxis faceB = bestFace(r.shiftB, tie, [&](int j) { return abs(r.shiftB[j]) - r.halfB[j] - r.reachA(j); });
    if (within.excludes(faceB.gap, -faceB.sign * b.axes[faceB.axis])) return false;
    const bool onB = b.fixed ? faceB.gap >= faceA.gap - kFacePreference : faceB.gap > faceA.gap + kFacePreference;
    const Side side{onB ? faceB : faceA, onB, onB ? b : a, onB ? a : b};

    const Clip clip = onB ? Clip(side.face, r.halfB, r.halfA, r.shiftB, [&](int m, int j) { return r.cosine[j][m]; })
                          : Clip(side.face, r.halfA, r.halfB, r.shiftA, [&](int m, int j) { return r.cosine[m][j]; });
    Real least = std::numeric_limits<Real>::infinity();
    for (int i = 0; i < clip.count(); ++i) least = std::min(least, clip.gap(clip[i]));
    const bool found = clip.count() >= 3 && least < margin;
    // Выбор между гранью и парой рёбер — как в общем пути (finitePatch): точка обрезки ближе порога — рёбра ничего не изменят.
    const Real floor = found ? least + kEdgePreference : std::min(side.face.gap, kEdgePreference), bound = std::min(floor, margin);
    if (!found || abs(least) + tie > bound) {
        const EdgeAxis edges = bestEdges(r, a, b, bound, tie);
        if (edges.i >= 0) {
            if (within.excludes(edges.gap, edges.normal)) return false;
            if (edgeContact(a, b, edges, to)) return true;
            if (!found) return false;
        }
    }
    if (found) return addCorners(clip, side, a, b, before, to), true;
    if (!(side.face.gap < -tie)) return false;
    return addDeepest(side, a, b, to), true;
}

} // namespace kp::boxstep
