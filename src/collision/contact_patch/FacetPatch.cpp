// Касание тела с треугольником рельефа. Рельеф — неподвижная сетка треугольников (CompoundBodyBuilder::ground):
// каждый из них — призма, у которой треугольник (Facet) сверху, а три стены под его сторонами. Касание считается
// с одним треугольником, и стены нужны, чтобы понять, чьё оно: тело, ушедшее за стену, касается уже соседа.
//
// Четыре плоскости — треугольник и три стены — лежат в Lanes по одной на полосу: полоса 0 — треугольник,
// полосы 1–3 — стены под его сторонами 0–2, нормали наружу призмы. Расстояния до всех четырёх — одной командой.
// Файл собран с AVX2: Lanes — четыре числа в одном регистре.
//
// Порядок проверки пары: тело дальше нужного от плоскости — касания нет (excludes); касание заведомо у соседнего
// треугольника — пара пока не нужна (neighbourSlack); многогранник — обрезка его грани тремя стенами (FacetClip);
// круглое тело — формулы collideRound.

#include "FacetPatch.hpp"
#include "ReducePatch.hpp"
#include "collision/narrowphase/HullClip.hpp"
#include "collision/shapes/ConvexHull.hpp"
#include "collision/shapes/Facet.hpp"

#include <algorithm>
#include <limits>

namespace kp {
namespace {

inline Lanes absolute(Lanes v) { return v < Lanes{} ? -v : v; }

// Один вектор на всех полосах.
Lanes3 onAllLanes(Vector3 v) { return {all(v.x), all(v.y), all(v.z)}; }

// Тело и призма треугольника в осях призмы; места — от её центра. Всё, что нужно паре, считается по полосам Lanes:
// высота центра тела над четырьмя плоскостями и косинусы осей тела с их нормалями.
struct FacetPair {
    const PlacedPart &prism, &body;
    const Facet& facet;
    const PartCore& core; // форма тела
    bool prismIsB;
    Vector3 prismToBody; // от центра призмы к центру тела, мир
    Vector3 bodyCentre;  // то же в осях призмы
    Lanes height;        // центр тела над плоскостями, м
    // Косинус между осью тела и нормалью плоскости: [ось][плоскость]. У круглого тела нужна только ось y,
    // остальные две — нули.
    Lanes cosine[3] = {};

    FacetPair(const PlacedPart& prismPart, const Facet& triangle, const PlacedPart& bodyPart, const PartCore& bodyCore,
              bool isPrismB)
        : prism(prismPart),
          body(bodyPart),
          facet(triangle),
          core(bodyCore),
          prismIsB(isPrismB),
          prismToBody(bodyPart.centre - prismPart.centre),
          bodyCentre(toPrismAxes(prismToBody)),
          height(dotNormals(bodyCentre) - triangle.offset) {
        cosine[1] = dotNormals(toPrismAxes(body.axes[1]));
        if (core.hull) {
            cosine[0] = dotNormals(toPrismAxes(body.axes[0]));
            cosine[2] = dotNormals(toPrismAxes(body.axes[2]));
        }
    }

    Vector3 toPrismAxes(Vector3 v) const { return {prism.axes[0].dot(v), prism.axes[1].dot(v), prism.axes[2].dot(v)}; }
    // Нормаль треугольника наружу призмы, мир.
    Vector3 triangleNormal() const {
        const Vector3 n = facet.face.normal;
        return n.x * prism.axes[0] + n.y * prism.axes[1] + n.z * prism.axes[2];
    }
    // Нормаль плоскости в осях тела.
    Vector3 normalInBodyAxes(int plane) const { return {cosine[0][plane], cosine[1][plane], cosine[2][plane]}; }
    // Составляющие места p вдоль нормалей плоскостей, м; p задано в осях тела от его центра.
    Lanes alongNormals(Vector3 p) const { return p.x * cosine[0] + p.y * cosine[1] + p.z * cosine[2]; }

    // Докуда тело достаёт от своего центра против нормалей плоскостей, м.
    Lanes reach() const {
        // Брусок: Σ полуразмер · |косинус|.
        if (body.isBox())
            return body.halfExtents.x * absolute(cosine[0]) + body.halfExtents.y * absolute(cosine[1]) +
                   body.halfExtents.z * absolute(cosine[2]);

        // Многогранник: до самой низкой вершины против нормали, и скругление.
        if (core.hull) {
            Lanes lowest = all(std::numeric_limits<Real>::infinity());
            for (const Vector3& p : core.hull->vertices()) lowest = kp::smaller(lowest, alongNormals(p));
            return core.roundingRadius - lowest;
        }

        // Тело вращения: отрезок оси, цилиндр вокруг него и скругление. axisCosine — |косинус| угла оси y с
        // нормалью.
        const Lanes axisCosine = absolute(cosine[1]);
        const Lanes segmentReach = core.halfLength * axisCosine + core.roundingRadius;
        if (core.coreRadius > 0)
            return segmentReach + core.coreRadius * root(kp::larger(1 - axisCosine * axisCosine, Lanes{}));
        return segmentReach;
    }

    // Зазор gap по полосам: если он хотя бы вдоль одной плоскости больше нужного касанию (Within::excludes), эта
    // плоскость разделяет тело и призму.
    bool excludes(const Within& within, Lanes gap) const {
        Lanes allowed = all(within.maxSeparation);
        if (within.motion) { // PairMotion::needed сразу вдоль четырёх нормалей
            const Vector3 shift = within.motion->shift;
            // Сближение −n · shift вдоль нормали n от A к B; у призмы B нормаль смотрит к A, и знак обратный.
            const Lanes closing = (prismIsB ? Real(1) : Real(-1)) * dotNormals(toPrismAxes(shift));
            allowed = kp::smaller(allowed, within.motion->restingGap + within.motion->rotationShift + kContactDistance +
                                               Real(0.5) * (shift.length() + closing));
        }
        if (!any(gap > allowed)) return false;
        within.separationBound = largest(gap);
        return true;
    }

    // Запас, м: на сколько тело может сдвинуться, пока касание заведомо принадлежит соседнему треугольнику.
    // Не больше нуля — неизвестно, и решает точный расчёт. bodyReach — reach(), boundary — допуск у стены.
    Real neighbourSlack(Lanes bodyReach, Real boundary) const {
        const Lanes gap = height - bodyReach;

        // Многогранник: стена, снаружи которой он целиком дальше boundary, не оставляет от его грани ничего.
        // Скруглённый многогранник — неизвестно.
        if (core.hull)
            return core.roundingRadius > 0 ? 0 : std::max(gap[1], std::max(gap[2], gap[3])) - boundary - kUndecidedBand;

        // Круглое тело: центр ниже плоскости треугольника — над телом другой треугольник, и касание его. Иначе
        // каждая стена, снаружи которой стоит ядро тела, может отдать касание соседу.
        Real slack = -height[0] - kUndecidedBand;
        for (int side = 0; side < 3; ++side)
            if (gap[side + 1] + core.roundingRadius > kUndecidedBand)
                slack = std::max(slack, slackBeyondWall(side, bodyReach));
        return slack;
    }

    // Тело целиком ниже дна призмы больше чем на margin, м.
    bool below(Real margin) const {
        if (height[0] > -facet.thickness) return false;
        Real top = -std::numeric_limits<Real>::infinity();
        for (const Vector3& p : core.hull->vertices()) top = std::max(top, height[0] + alongNormals(p)[0]);
        return -top - facet.thickness > margin;
    }

private:
    // Полоса у границы условия, м: внутри неё условию не верят, и решает точный расчёт.
    static constexpr Real kUndecidedBand = Real(1e-5);

    // Проекции вектора, заданного в осях призмы, на нормали плоскостей.
    Lanes dotNormals(Vector3 v) const { return v.x * facet.normal.x + v.y * facet.normal.y + v.z * facet.normal.z; }

    // Круглое тело стоит снаружи стены стороны side, и ближайшее к нему место рельефа может лежать на соседнем
    // треугольнике, а не на этой стороне. Это так, если для каждой точки q ядра тела и каждого места p стороны
    // (apex − p) · (q − p) > 0, по образцу HullRoundPair::isNearestOnTerrain; apex — дальняя вершина соседа. По p это
    // условие квадратично, поэтому вместо него проверяются четыре плоскости, и ядро должно лежать снаружи каждой
    // (по плоскости на полосу):
    //   0: сама стена стороны;
    //   1: плоскость через сторону, поперечная соседу, — её нормаль идёт по соседу от стороны к apex;
    //   2 и 3: плоскости поперёк двух других сторон соседа, в концах нашей стороны.
    // Что четырёх плоскостей хватает для всех p, не доказано; для произвольной точки q это неверно.
    // Ответ — на сколько ядро отстоит от ближайшей из них, м; ноль — оно не снаружи всех, и это неизвестно.
    Real slackBeyondWall(int side, Lanes bodyReach) const {
        const Vector3 out = facet.wall(side);
        const Vector3 apex = facet.across[side];
        const Vector3 fromStart = apex - facet.corner[side];
        const Vector3 fromEnd = apex - facet.corner[(side + 1) % 3];
        const Vector3 towardApex = out.dot(fromStart) * out + facet.rise[side] * facet.face.normal;
        const Vector3 apexToBody = bodyCentre - apex;
        const Vector3 axis = toPrismAxes(body.axes[1]);

        const Lanes3 normals{{out.x, towardApex.x, fromStart.x, fromEnd.x},
                             {out.y, towardApex.y, fromStart.y, fromEnd.y},
                             {out.z, towardApex.z, fromStart.z, fromEnd.z}};
        // Для каждой плоскости — вектор от её опорной точки (начала или конца стороны) к apex.
        const Lanes3 apexFromAnchor{{fromStart.x, fromStart.x, fromStart.x, fromEnd.x},
                                    {fromStart.y, fromStart.y, fromStart.y, fromEnd.y},
                                    {fromStart.z, fromStart.z, fromStart.z, fromEnd.z}};
        const Lanes slope = dot(normals, onAllLanes(axis));
        const Lanes square = dot(normals, normals);
        const Lanes length = root(square);

        // Расстояние центра до плоскостей, умноженное на длину нормали, минус вынос ядра: отрезка оси и кромки.
        Lanes past = dot(normals, apexFromAnchor + onAllLanes(apexToBody)) - core.halfLength * absolute(slope);
        if (core.coreRadius > 0) past -= core.coreRadius * root(kp::larger(square - slope * slope, Lanes{}));
        if (any(~(past > kUndecidedBand * length))) return 0;

        Real slack = kp::least(past / length) - kUndecidedBand;

        // При тупом угле ближайшее место могло бы быть и на другой стороне. Запас — на сколько верхняя точка ядра
        // вдоль нормали той стены ниже её плоскости; тело симметрично относительно центра, поэтому вверх оно
        // достаёт на столько же, на сколько вниз.
        for (int other = 0; other < 3; ++other)
            if (other != side && facet.wall(other).dot(out) > 0)
                slack = std::min(slack,
                                 core.roundingRadius - height[other + 1] - bodyReach[other + 1] - kUndecidedBand);
        return slack;
    }
};

// Грань тела, обращённая к треугольнику, обрезанная его стенами (Сазерленд — Ходжман, как clip::halfPlane): что
// вылезло за стену, отброшено, а ребро, пересёкшее стену, получает новый угол на ней. Расстояния до плоскостей
// вдоль ребра линейны, поэтому новый угол получает их той же долей ребра, что и своё место.
class FacetClip {
public:
    struct Corner {
        Lanes position; // место в осях тела от его центра, м
        Lanes over;     // расстояния до плоскостей, м: полоса 0 — зазор над треугольником, 1–3 — снаружи стен
        std::uint32_t id;
        int vertex;
    };
    // Углов не больше kMaxCorners: у грани их не более kMaxCorners − 3, и каждая из трёх стен добавляет не больше
    // одного.
    static constexpr int kMaxCorners = 32;

    explicit FacetClip(const FacetPair& pair) : m_pair(pair) {}

    // Строит многоугольник: грань тела, обращённая к треугольнику, обрезанная тремя стенами. Ложь — у грани
    // слишком много вершин. Если нужной грани нет, углов просто нет.
    bool clipFacingFace(Real boundary) {
        const HullView hull = viewOf(*m_pair.core.hull);
        const int facing = facingFace(hull);
        if (facing < 0) return true;
        if (hull.faces[facing].count + 3 > kMaxCorners) return false;

        for (; m_count < hull.faces[facing].count; ++m_count) {
            const int vertex = clip::corner(hull, facing, m_count);
            const Vector3 p = hull.vertices[vertex];
            m_points[0][m_count] = {packed(p), m_pair.height + m_pair.alongNormals(p), clip::vertexId(vertex), vertex};
        }
        for (int side = 0; side < 3; ++side)
            cutByWall(side, std::min(boundary, m_pair.facet.shortest / kShortestSideDivisor));
        return true;
    }

    int count() const { return m_count; }
    const Corner& operator[](int i) const { return m_points[m_current][i]; }

    // Самый низкий угол над треугольником, м.
    Real lowestGap() const {
        Real gap = std::numeric_limits<Real>::infinity();
        for (int i = 0; i < m_count; ++i) gap = std::min(gap, (*this)[i].over[0]);
        return gap;
    }

private:
    // Допуск у стены не больше короткой стороны треугольника, делённой на это число.
    static constexpr Real kShortestSideDivisor = 100;

    // Номер грани тела, обращённой к треугольнику сильнее всех; −1 — нет такой.
    int facingFace(const HullView& hull) const {
        const Vector3 up = m_pair.normalInBodyAxes(0);
        if (!m_pair.body.isBox())
            return clip::incidentPolygon(hull, hull.vertices, up, [&](int i) { return hull.faces[i].normal; });

        const Real along[3] = {up.x, up.y, up.z}; // грани бруска: −x, +x, −y, …
        int axis = 0;
        for (int k = 1; k < 3; ++k)
            if (abs(along[k]) > abs(along[axis])) axis = k;
        return 2 * axis + (along[axis] < 0);
    }

    // Отсекает углы, что вылезли за стену side. Угол ближе к стене, чем boundary, лежит на ней и остаётся.
    void cutByWall(int side, Real boundary) {
        const Corner* from = m_points[m_current];
        Real outside[kMaxCorners];
        Real farthestOut = -std::numeric_limits<Real>::infinity();
        for (int i = 0; i < m_count; ++i) {
            outside[i] = from[i].over[side + 1];
            farthestOut = std::max(farthestOut, outside[i]);
        }
        if (farthestOut <= boundary) return;

        Corner* to = m_points[1 - m_current];
        int kept = 0;
        for (int i = 0; i < m_count; ++i) {
            const int next = i + 1 == m_count ? 0 : i + 1;
            if (outside[i] <= boundary) to[kept++] = from[i];
            const bool crosses = (outside[i] < -boundary && outside[next] > boundary) ||
                                 (outside[i] > boundary && outside[next] < -boundary);
            if (!crosses) continue;

            const Real t = outside[i] / (outside[i] - outside[next]);
            to[kept++] = {from[i].position + t * (from[next].position - from[i].position),
                          from[i].over + t * (from[next].over - from[i].over),
                          clip::crossingId(side, from[i].vertex, from[next].vertex),
                          outside[i] < 0 ? from[next].vertex : from[i].vertex};
        }
        m_count = kept;
        m_current = 1 - m_current;
    }

    const FacetPair& m_pair;
    int m_count = 0, m_current = 0;  // m_current — в каком из двух буферов лежит готовый многоугольник
    Corner m_points[2][kMaxCorners]; // два буфера: обрезка переписывает многоугольник из одного в другой
};

// Четыре точки из многих: те же, что в прошлом кадре, а если каких-то уже нет, заново (ReducePatch.hpp).
// Счёт ведётся в осях треугольника: поперёк его первой стороны, вдоль неё и вверх, на полпути до треугольника.
PatchIndices chooseCorners(const FacetClip& clip, const FacetPair& pair, std::uint32_t mark, const Contact* previous) {
    PatchIndices chosen{{0, 1, 2, 3}, clip.count()};
    const auto idOf = [&](int i) { return mark | clip[i].id; };
    if (clip.count() <= 4 || reusePreviousChoice(previous, clip.count(), idOf, chosen)) return chosen;

    const Vector3 alongFirstSide = pair.normalInBodyAxes(0).cross(pair.normalInBodyAxes(1));
    StepArray<reduction::CandidatePoint> points;
    points.reserve(size_t(clip.count()));
    for (int i = 0; i < clip.count(); ++i) {
        const Lanes over = clip[i].over;
        const Float3 position{float(over[1]), float(alongFirstSide.dot(unpacked(clip[i].position))),
                              float(Real(0.5) * over[0])};
        points.push_back({position, float(over[0]), i});
    }
    return reduction::choose(points, Float3{0, 0, 1});
}

// Записывает в касание до четырёх углов обрезки: каждый — вершина тела, и точка лежит посередине между ней и
// плоскостью треугольника.
void addCorners(const FacetClip& clip, const FacetPair& pair, const Contact* previous, Contact& to) {
    const std::uint32_t mark = pair.prismIsB ? kFaceOnB : 0;
    const PatchIndices chosen = chooseCorners(clip, pair, mark, previous);
    const Vector3 up = pair.triangleNormal();
    const Vector3 centre = pair.prismIsB ? Vector3{} : pair.prismToBody;
    const Vector3* axes = pair.body.axes;
    to.normal = toFloat(pair.prismIsB ? -up : up);
    to.pinnedA = to.pinnedB = true;

    for (int k = 0; k < chosen.pointCount; ++k) {
        const FacetClip::Corner& corner = clip[chosen.indices[k]];
        const Vector3 fromA = centre + (corner.position[0] * axes[0] + corner.position[1] * axes[1] +
                                        corner.position[2] * axes[2]);
        addPoint(to, pair.prismIsB ? pair.body : pair.prism, pair.prismIsB ? pair.prism : pair.body,
                 fromA - Real(0.5) * corner.over[0] * up, corner.over[0], mark | corner.id);
    }
}

// Многогранник: обрезка его грани стенами. Unknown — многогранник скруглён или у грани слишком много вершин.
TouchResult collidePolyhedron(const FacetPair& pair, const Within& within, Real boundary, const Contact* previous,
                              Contact& to) {
    if (pair.core.roundingRadius > 0) return TouchResult::Unknown;
    if (pair.below(within.maxSeparation)) return TouchResult::Apart;

    FacetClip clip(pair);
    if (!clip.clipFacingFace(boundary)) return TouchResult::Unknown;
    if (clip.count() < 3 || !(clip.lowestGap() < within.maxSeparation)) return TouchResult::Apart;

    addCorners(clip, pair, previous, to);
    return TouchResult::Touching;
}

} // namespace

TouchResult collideOnFacet(const PlacedPart& a, const PartCore& coreA, const PlacedPart& b, const PartCore& coreB,
                           const Within& within, Real boundary, const Contact* previous, SimplexCache& simplex,
                           Contact& to) {
    const bool prismIsB = coreB.facet;
    const FacetPair pair(prismIsB ? b : a, prismIsB ? *coreB.facet : *coreA.facet, prismIsB ? a : b,
                         prismIsB ? coreA : coreB, prismIsB);

    const Lanes reach = pair.reach();
    const bool isApart = pair.excludes(within, pair.height - reach);

    // Касание заведомо у соседнего треугольника: пару не надо проверять заново, пока тело не сдвинется на запас.
    const Real slack = pair.neighbourSlack(reach, boundary);
    if (slack > 0)
        within.separationBound = std::max(isApart ? within.separationBound : 0,
                                          kSpeculativeDistance + kContactDistance + slack);
    if (isApart || slack > 0) return TouchResult::Apart;

    return pair.core.hull ? collidePolyhedron(pair, within, boundary, previous, to)
                          : collideRound(a, coreA, b, coreB, within, previous, simplex, to);
}

} // namespace kp
