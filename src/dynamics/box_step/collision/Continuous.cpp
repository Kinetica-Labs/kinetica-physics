// Непрерывное столкновение быстрого тела, как b3SolveContinuous у Box3D: доля кадра до первого касания консервативным продвижением по пути
// «прямой сдвиг центра масс и нормированная интерполяция поворота».

#include "BodyPath.h"
#include <collision/narrowphase/Gjk.h>
#include <dynamics/box_step/ShapePairs.h>

#include <algorithm>

namespace kp {
namespace {

using boxstep::PlacedPart;

constexpr Real kLinearSlop = 0.005;            // м, B3_LINEAR_SLOP: на таком зазоре путь кончается
constexpr Real kReached = Real(0.25) * kLinearSlop; // м: ближе к нему продвигаться незачем

// Докуда форма достаёт от своего центра вдоль n, м.
Real supportReach(const Body& proxy, Vector3 n)
{
    const Vector3 local = proxy.orientation.rotateInverse(n);
    return local.dot(proxy.shape->support(local)) + proxy.shape->radius;
}

// Радиус скругления, м; у бруска его нет, и форма не читается.
Real rounding(const PlacedPart& part, const Body& proxy) { return part.isBox() ? Real(0) : proxy.shape->radius; }

// Плечо, на котором поворот turn двигает поверхность части, м. Тело вращения от поворота вокруг своей оси не меняется: считаются поворот
// самой оси и сдвиг центра части.
Real leverOf(const PlacedPart& part, const Body& proxy, Quaternion turn)
{
    const Real arm = part.arm.length();
    if (part.isBox() || proxy.shape->hull()) return arm + part.radius + rounding(part, proxy);
    const Vector3 about{turn.x, turn.y, turn.z};
    const Real sine = about.length();
    return arm + (sine > 0 ? part.radius * about.cross(part.axes[1]).length() / sine : Real(0));
}

} // namespace

// Путь части за кадр. Точка на расстоянии r от центра масс на доле t отходит от отрезка между своими концами на
// r (1 − cos(θ/2)) (1 − u²) / √(1 + u² tg²(θ/4)), где θ — угол поворота и u = 2t − 1: не дальше bend. Поэтому зазор вдоль постоянной оси не
// меньше линейного между концами пути без bend. Радиус r — плечо lever.
struct ShapePairSearch::Sweep {
    const PlacedPart& part;
    const Body& proxy;
    Vector3 delta;   // сдвиг центра масс, м
    Quaternion turn; // кратчайший поворот
    Real chord = 2 * Vector3{turn.x, turn.y, turn.z}.length();         // 2 sin(θ/2): поворот сдвигает точку не дальше chord · r
    Real lever = leverOf(part, proxy, turn);
    Vector3 shift = delta + turn.rotate(part.arm) - part.arm;            // центра части
    Real bend = lever * (1 - turn.w + Real(1e-5));                       // 1e-5 — на округление: решатель ведёт поворот во float
    Vector3 ends[3] = {turn.rotate(part.axes[0]), turn.rotate(part.axes[1]), turn.rotate(part.axes[2])}; // оси в конце пути

    Transform pose(Real t) const
    {
        const Quaternion turned = Quaternion{1 + t * (turn.w - 1), t * turn.x, t * turn.y, t * turn.z}.unit();
        return {part.centre - part.arm + t * delta + turned.rotate(part.arm), turned * proxy.orientation};
    }

    Bounds bounds() const
    {
        const Real around = bend + kLinearSlop + rounding(part, proxy);
        const auto frame = [&](Vector3 centre, const Vector3 (&axes)[3]) {
            const Vector3 pad = part.frame(axes) + Vector3{around, around, around};
            return Bounds{centre - pad, centre + pad};
        };
        return enclosing(frame(part.centre, part.axes), frame(part.centre + shift, ends));
    }

    // Доля, раньше которой часть не подойдёт к другой, other, на target, м: наибольшая по осям граней (у круглых тел — по линии центров).
    // 0 — в начале пути они по этим осям не разделены; не меньше limit — путь до limit свободен. Вдоль грани, у которой часть уже есть и
    // под которую не уйдёт глубже kLinearSlop, удара нет: следующий треугольник пола — продолжение опоры, а не стена.
    Real freeShare(const PlacedPart& other, const Body& otherProxy, Real target, Real limit) const
    {
        const Vector3 apart = part.centre - other.centre;
        Real share = 0;
        const auto clear = [&](Vector3 n) {
            if (apart.dot(n) < 0) n = -n;
            const Real gap = apart.dot(n) - (other.isBox() ? other.reach(other.axes, n) : supportReach(otherProxy, n)) - bend;
            const Real start = gap - (part.isBox() ? part.reach(part.axes, n) : supportReach(proxy, -n));
            if (start < -kLinearSlop) return false;
            const Real end = gap + shift.dot(n) - (part.isBox() ? part.reach(ends, n) : supportReach(proxy, -turn.rotateInverse(n)));
            if (start <= boxstep::kSpeculation && end >= -kLinearSlop) share = 1;
            else if (start - target > kReached) share = std::max(share, end > target ? Real(1) : (start - target) / (start - end));
            return share >= limit;
        };
        const auto any = [&](const Vector3 (&axes)[3]) { return clear(axes[0]) || clear(axes[1]) || clear(axes[2]); };
        const auto anyFace = [&](const ConvexHull& hull) {
            const auto& faces = hull.faces();
            const size_t from = hull.outerFace < 0 ? 0 : size_t(hull.outerFace), end = hull.outerFace < 0 ? faces.size() : from + 1;
            for (size_t f = from; f < end; ++f) {
                const Vector3 n = faces[f].normal;
                if (clear(n.x * other.axes[0] + n.y * other.axes[1] + n.z * other.axes[2])) return true;
            }
            return false;
        };
        const ConvexHull* hull = other.isBox() ? nullptr : otherProxy.shape->hull();
        if ((other.isBox() && any(other.axes)) || (hull && anyFace(*hull)) || (part.isBox() && any(part.axes))) return share;
        if (part.isBox() && other.isBox()) any(ends);
        else if (apart.lengthSquare() > 0) clear((1 / apart.length()) * apart);
        return share;
    }

    // Доля до касания с other, не меньше from; limit — его нет. На текущей разделяющей оси расстояние за единицу доли сокращается не больше
    // чем на −n · delta + ω r, где у нормированной интерполяции ω = 4 sin(θ/2) / (1 + cos(θ/2)).
    Real firstHit(const Body& other, Real target, Real from, Real limit) const
    {
        const Real rotation = 2 * chord / (1 + turn.w) * lever;
        Real t = from;
        for (int i = 0; i < 25; ++i) {
            const ClosestPoints gap = closestPoints(*other.shape, other.pose(), *proxy.shape, pose(t));
            if (gap.coresOverlap || gap.distance <= target + kReached) return t > 0 ? t : limit; // с начала пути рядом — дело решателя
            const Real approach = rotation - gap.normal.dot(delta);
            if (approach <= 0) return limit;
            t += (gap.distance - target) / approach;
            if (t >= limit) return limit;
        }
        return limit;
    }
};

ShapePairSearch::Obstacle ShapePairSearch::obstacle(int body, Vector3 move) const
{
    const int first = m_firstPart[size_t(body)];
    if (first == m_firstPart[size_t(body) + 1]) return Obstacle::none;
    if (m_traits[size_t(first)].still) return m_parts[size_t(first)].fixed ? Obstacle::fixed : Obstacle::none;
    const Real limit = boxstep::kFastShare * m_span[size_t(body)].inner;
    return move.lengthSquare() <= limit * limit ? Obstacle::slow : Obstacle::none;
}

bool ShapePairSearch::fast(int body, const Body& at, Vector3 delta, Quaternion turn) const
{
    const int first = m_firstPart[size_t(body)];
    if (first == m_firstPart[size_t(body) + 1]) return false;
    return m_parts[size_t(first)].fast || delta.length() + swing(body, at, {2 * turn.x, 2 * turn.y, 2 * turn.z}) > boxstep::kFastShare * m_span[size_t(body)].inner;
}

// Мешает ли часть other пути тела body. Касающихся ведёт решатель: ведро, которое тянут вдоль соседнего, путь не укорачивает.
bool ShapePairSearch::obstructs(int other, int body, const Obstacles& obstacles) const
{
    const int b = m_owners[size_t(other)].first;
    if (b == body || obstacles.kind[b] == Obstacle::none) return false;
    const int first = std::min(body, b), second = std::max(body, b);
    if (obstacles.kind[b] == Obstacle::slow && obstacles.touching(first, second)) return false;
    return touches(m_traits[size_t(other)].filter, m_traits[size_t(m_firstPart[size_t(body)])].filter) &&
           (m_jointed.empty() || !std::binary_search(m_jointed.begin(), m_jointed.end(), std::make_pair(first, second)));
}

Real ShapePairSearch::sweepFraction(int body, Vector3 delta, Quaternion turn, const Obstacles& obstacles) const
{
    if (turn.w < 0) turn = {-turn.w, -turn.x, -turn.y, -turn.z};
    Real limit = 1;
    for (int k = m_firstPart[size_t(body)]; k < m_firstPart[size_t(body) + 1]; ++k) {
        const PlacedPart& part = m_parts[size_t(k)];
        if (!part.isBox() && !m_proxies[size_t(k)].shape) continue;
        const Sweep sweep{part, m_proxies[size_t(k)], delta, turn};
        if (part.compound && sweep.shift.length() + sweep.chord * part.radius <= boxstep::kFastShare * m_extent[size_t(k)].inner) continue;
        m_tree.query(sweep.bounds(), obstacles.branches, [&](int other) {
            if (!obstructs(other, body, obstacles)) return;
            const PlacedPart& still = m_parts[size_t(other)];
            const Body& proxy = m_proxies[size_t(other)];
            const Real target = std::max(kLinearSlop - rounding(still, proxy) - rounding(part, sweep.proxy), -kLinearSlop);
            const Real share = sweep.freeShare(still, proxy, target, limit);
            if (share < limit) limit = sweep.firstHit(proxy, target, share, limit);
        });
    }
    return limit;
}

} // namespace kp
