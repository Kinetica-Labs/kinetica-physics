#include "FacetPatch.h"
#include "ReducePatch.h"
#include <collision/narrowphase/HullClip.h>
#include <collision/shapes/Facet.h>
#include <dynamics/box_step/ShapeTree.h>

#include <algorithm>
#include <limits>

namespace kp::boxstep {
namespace {

inline Lanes size(Lanes v) { return v < Lanes{} ? -v : v; }

struct OnFacet {
    const PlacedPart &ground, &body;
    const Facet& facet;
    const PartCore& core;
    bool onB;        // призма — тело b
    Vector3 between; // от её центра к центру тела, мир
    Vector3 centre;  // то же в её осях
    Lanes height;    // центр тела над плоскостями, м
    Lanes cosine[3]; // нормали плоскостей вдоль осей тела; у круглого нужна одна — вдоль его оси y

    OnFacet(const PlacedPart& of, const Facet& triangle, const PlacedPart& on, const PartCore& shape, bool second)
        : ground(of), body(on), facet(triangle), core(shape), onB(second), between(on.centre - of.centre), centre(inward(between)),
          height(onNormals(centre) - triangle.offset)
    {
        cosine[1] = along(body.axes[1]);
        if (core.hull) cosine[0] = along(body.axes[0]), cosine[2] = along(body.axes[2]);
    }
    Vector3 inward(Vector3 v) const { return {ground.axes[0].dot(v), ground.axes[1].dot(v), ground.axes[2].dot(v)}; }
    // Проекции вектора — в осях призмы и мира — на нормали плоскостей.
    Lanes onNormals(Vector3 v) const { return v.x * facet.normal.x + v.y * facet.normal.y + v.z * facet.normal.z; }
    Lanes along(Vector3 v) const { return onNormals(inward(v)); }
    Vector3 upwards() const { const Vector3 n = facet.face.normal; return n.x * ground.axes[0] + n.y * ground.axes[1] + n.z * ground.axes[2]; }
    // Место в осях тела от его центра: вдоль нормалей плоскостей.
    Lanes across(Vector3 p) const { return p.x * cosine[0] + p.y * cosine[1] + p.z * cosine[2]; }
    // Нормаль плоскости в осях тела.
    Vector3 inBody(int plane) const { return {cosine[0][plane], cosine[1][plane], cosine[2][plane]}; }

    // На столько тело достаёт от своего центра против нормалей, м.
    Lanes reach() const
    {
        if (body.isBox()) return body.half.x * size(cosine[0]) + body.half.y * size(cosine[1]) + body.half.z * size(cosine[2]);
        if (core.hull) {
            Lanes least = all(std::numeric_limits<Real>::infinity());
            for (const Vector3& p : core.hull->vertices()) least = kp::smaller(least, across(p));
            return core.skin - least;
        }
        const Lanes slant = size(cosine[1]), flat = core.half * slant + core.skin;
        return core.rim > 0 ? flat + core.rim * root(kp::larger(1 - slant * slant, Lanes{})) : flat;
    }
    // Зазор хоть вдоль одной плоскости — больше, чем нужно касанию (Within::excludes): она разделяет тело и призму.
    bool excludes(const Within& within, Lanes gap) const
    {
        Lanes most = all(within.margin);
        if (within.motion) { // PairMotion::needed вдоль всех нормалей
            const Vector3 shift = within.motion->shift;
            const Lanes closing = (onB ? Real(1) : Real(-1)) * along(shift);
            most = kp::smaller(most, within.motion->near + within.motion->turn + kContactDistance + Real(0.5) * (shift.length() + closing));
        }
        return any(gap > most) && (within.far = largest(gap), true);
    }
    // Касание — не этого треугольника, и останется не его, пока тело не пройдёт столько, м; не больше нуля — неизвестно. reach — reach().
    Real spare(Lanes reach, Real boundary) const
    {
        const Lanes gap = height - reach;
        if (core.hull) return core.skin > 0 ? 0 : std::max(gap[1], std::max(gap[2], gap[3])) - boundary - kLoose; // от грани тела стена не оставит ничего
        Real most = -height[0] - kLoose; // центр под треугольником: держит тот, что над ним
        for (int side = 0; side < 3; ++side)
            if (gap[side + 1] + core.skin > kLoose) most = std::max(most, behind(side, reach));
        return most;
    }
    // Круглое тело за стеной стороны, и к каждой его точке q соседний треугольник ближе любого места p стороны: (far − p) · (q − p) > 0, как в
    // AboveHull::nearest. По p и q это линейно: хватает плоскости поперёк соседа через сторону и плоскостей поперёк двух других его сторон.
    Real behind(int side, Lanes reach) const
    {
        const Vector3 out = facet.wall(side), far = facet.across[side], from = far - facet.corner[side], till = far - facet.corner[(side + 1) % 3];
        const Vector3 over = out.dot(from) * out + facet.rise[side] * facet.face.normal, at = centre - far, axis = inward(body.axes[1]);
        const Lanes3 way{{out.x, over.x, from.x, till.x}, {out.y, over.y, from.y, till.y}, {out.z, over.z, from.z, till.z}};
        const Lanes3 start{{from.x, from.x, from.x, till.x}, {from.y, from.y, from.y, till.y}, {from.z, from.z, from.z, till.z}};
        const Lanes slope = dot(way, {all(axis.x), all(axis.y), all(axis.z)}), square = dot(way, way), length = root(square);
        Lanes past = dot(way, start + Lanes3{all(at.x), all(at.y), all(at.z)}) - core.half * size(slope);
        if (core.rim > 0) past -= core.rim * root(kp::larger(square - slope * slope, Lanes{}));
        if (any(~(past > kLoose * length))) return 0;
        Real least = kp::least(past / length) - kLoose;
        for (int other = 0; other < 3; ++other) // угол тупой: ближайшее место могло бы быть и на той стороне
            if (other != side && facet.wall(other).dot(out) > 0) least = std::min(least, core.skin - height[other + 1] - reach[other + 1] - kLoose);
        return least;
    }
    // Тело целиком под призмой: до её дна — depth, м, и больше.
    bool below(Real margin) const
    {
        if (height[0] > -facet.thickness) return false;
        Real top = -std::numeric_limits<Real>::infinity();
        for (const Vector3& p : core.hull->vertices()) top = std::max(top, height[0] + across(p)[0]);
        return -top - facet.thickness > margin;
    }

private:
    static constexpr Real kLoose = Real(1e-5); // м: ближе к границе условия ответ даёт точный расчёт
};

// Грань тела, обращённая к треугольнику, обрезанная его стенами (Сазерленд — Ходжман, как clip::halfPlane). Расстояния до плоскостей вдоль
// ребра линейны: новая точка получает их той же долей ребра, что и место.
class FacetClip {
public:
    struct Corner {
        Lanes at, over; // место — в осях тела от его центра; расстояния до плоскостей, м
        std::uint32_t id;
        int vertex;
    };
    static constexpr int kMost = 32; // стена добавляет не больше одной вершины

    explicit FacetClip(const OnFacet& on) : pair(on) {}
    // Ложь — вершин у грани слишком много.
    bool run(Real boundary)
    {
        const HullView hull = viewOf(*pair.core.hull);
        const int facing = incident(hull);
        if (facing < 0 || hull.faces[facing].count + 3 > kMost) return facing < 0;
        for (; m_count < hull.faces[facing].count; ++m_count) {
            const int vertex = clip::corner(hull, facing, m_count);
            const Vector3 p = hull.vertices[vertex];
            m_points[0][m_count] = {packed(p), pair.height + pair.across(p), clip::vertexId(vertex), vertex};
        }
        for (int side = 0; side < 3; ++side) cut(side, std::min(boundary, pair.facet.shortest / 100));
        return true;
    }
    int count() const { return m_count; }
    const Corner& operator[](int i) const { return m_points[m_now][i]; }
    Real least() const
    {
        Real gap = std::numeric_limits<Real>::infinity();
        for (int i = 0; i < m_count; ++i) gap = std::min(gap, (*this)[i].over[0]);
        return gap;
    }

private:
    int incident(const HullView& hull) const
    {
        const Vector3 up = pair.inBody(0);
        if (!pair.body.isBox()) return clip::incidentPolygon(hull, hull.vertices, up, [&](int i) { return hull.faces[i].normal; });
        const Real along[3] = {up.x, up.y, up.z}; // грани бруска: −x, +x, −y, …
        int axis = 0;
        for (int k = 1; k < 3; ++k)
            if (abs(along[k]) > abs(along[axis])) axis = k;
        return 2 * axis + (along[axis] < 0);
    }
    void cut(int side, Real boundary)
    {
        const Corner* from = m_points[m_now];
        Real out[kMost], most = -std::numeric_limits<Real>::infinity();
        for (int i = 0; i < m_count; ++i) out[i] = from[i].over[side + 1], most = std::max(most, out[i]);
        if (most <= boundary) return;
        Corner* to = m_points[1 - m_now];
        int kept = 0;
        for (int i = 0; i < m_count; ++i) {
            const int j = i + 1 == m_count ? 0 : i + 1;
            if (out[i] <= boundary) to[kept++] = from[i];
            if (!((out[i] < -boundary && out[j] > boundary) || (out[i] > boundary && out[j] < -boundary))) continue;
            const Real t = out[i] / (out[i] - out[j]);
            to[kept++] = {from[i].at + t * (from[j].at - from[i].at), from[i].over + t * (from[j].over - from[i].over),
                          clip::crossingId(side, from[i].vertex, from[j].vertex), out[i] < 0 ? from[j].vertex : from[i].vertex};
        }
        m_count = kept, m_now = 1 - m_now;
    }

    const OnFacet& pair;
    int m_count = 0, m_now = 0;
    Corner m_points[2][kMost];
};

// Четыре точки из многих — прежние, а если каких-то уже нет, заново (ReducePatch.h). Счёт — в осях треугольника: поперёк его первой стороны,
// вдоль неё и вверх.
PatchIndices chooseCorners(const FacetClip& clip, const OnFacet& pair, std::uint32_t mark, const Contact* before)
{
    PatchIndices chosen{{0, 1, 2, 3}, clip.count()};
    if (clip.count() <= 4 || sameChoice(before, clip.count(), [&](int i) { return mark | clip[i].id; }, chosen)) return chosen;
    const Vector3 side = pair.inBody(0).cross(pair.inBody(1));
    StepArray<reduction::Vertex> points;
    points.reserve(size_t(clip.count()));
    for (int i = 0; i < clip.count(); ++i) {
        const Lanes over = clip[i].over;
        points.push_back({F3{float(over[1]), float(side.dot(unpacked(clip[i].at))), float(Real(0.5) * over[0])}, float(over[0]), i});
    }
    return reduction::choose(points, F3{0, 0, 1});
}

Meeting collidePolyhedron(const OnFacet& pair, const Within& within, Real boundary, const Contact* before, Contact& to)
{
    if (pair.core.skin > 0) return Meeting::unknown;
    if (pair.below(within.margin)) return Meeting::apart;
    FacetClip clip(pair);
    if (!clip.run(boundary)) return Meeting::unknown;
    if (clip.count() < 3 || !(clip.least() < within.margin)) return Meeting::apart;
    const std::uint32_t mark = pair.onB ? 0x40000000u : 0;
    const PatchIndices chosen = chooseCorners(clip, pair, mark, before);
    const Vector3 up = pair.upwards(), centre = pair.onB ? Vector3{} : pair.between, *axes = pair.body.axes;
    to.normal = narrow(pair.onB ? -up : up), to.pinnedA = to.pinnedB = true;
    for (int k = 0; k < chosen.count; ++k) {
        const FacetClip::Corner& p = clip[chosen.ids[size_t(k)]];
        const Vector3 place = centre + (p.at[0] * axes[0] + p.at[1] * axes[1] + p.at[2] * axes[2]);
        addPoint(to, pair.onB ? pair.body : pair.ground, pair.onB ? pair.ground : pair.body, place - Real(0.5) * p.over[0] * up, p.over[0], mark | p.id);
    }
    return Meeting::touching;
}

} // namespace

Meeting collideOnFacet(const PlacedPart& a, const PartCore& coreA, const PlacedPart& b, const PartCore& coreB, const Within& within, Real boundary,
                       const Contact* before, SimplexCache& simplex, Contact& to)
{
    const bool onB = coreB.facet;
    const OnFacet pair(onB ? b : a, onB ? *coreB.facet : *coreA.facet, onB ? a : b, onB ? coreA : coreB, onB);
    const Lanes reach = pair.reach();
    const bool away = pair.excludes(within, pair.height - reach);
    const Real spare = pair.spare(reach, boundary);
    if (spare > 0) within.far = std::max(away ? within.far : 0, kSpeculation + kContactDistance + spare);
    if (away || spare > 0) return Meeting::apart;
    return pair.core.hull ? collidePolyhedron(pair, within, boundary, before, to) : collideRound(a, coreA, b, coreB, within, before, simplex, to);
}

} // namespace kp::boxstep
