// Проверка пути быстрого тела в основном шаге (RealtimeStep): какую долю кадра тело пройдёт до первого удара.
// Касания ищутся по позам начала кадра, и тело, проходящее за кадр больше половины своей меньшей полутолщины,
// пролетело бы тонкое препятствие насквозь. Как b3SolveContinuous у Box3D: путь — прямой сдвиг центра масс и
// нормированная интерполяция поворота, продвижение к препятствию консервативное. Идея та же, что в
// narrowphase/TimeOfImpact.hpp (Mirtich 1996), но задача другая: там пара тел и время их удара для точного
// шага, здесь одно быстрое тело против остановленных.

#include "BodyPath.hpp"
#include "ContactSearch.hpp"
#include "collision/narrowphase/ClosestPoints.hpp"

#include <algorithm>

namespace kp {
namespace {

constexpr Real kReached = Real(0.25) * kLinearSlop; // м: ближе к цели продвигаться незачем
constexpr Real kTurnError = Real(1e-5);             // ошибка округления поворота: решатель ведёт его во float
constexpr int kMaxAdvances = 25;                    // шагов продвижения, дальше путь считается свободным

// Докуда форма достаёт от своего центра вдоль n, м.
Real supportReach(const Body& proxy, Vector3 n) {
    const Vector3 local = proxy.orientation.rotateInverse(n);
    return local.dot(proxy.shape->support(local)) + proxy.shape->radius;
}

// Радиус скругления, м; у бруска его нет, и форма не читается.
Real rounding(const PlacedPart& part, const Body& proxy) { return part.isBox() ? Real(0) : proxy.shape->radius; }

// Плечо, на котором поворот turn двигает поверхность части, м. Тело вращения от поворота вокруг своей оси не
// меняется: считаются поворот самой оси и сдвиг центра части.
Real leverOf(const PlacedPart& part, const Body& proxy, Quaternion turn) {
    const Real arm = part.arm.length();
    if (part.isBox() || proxy.shape->hull()) return arm + part.boundingRadius + rounding(part, proxy);

    const Vector3 about{turn.x, turn.y, turn.z};
    const Real sine = about.length();
    return arm + (sine > 0 ? part.boundingRadius * about.cross(part.axes[1]).length() / sine : Real(0));
}

// Проверяет оси по очереди и останавливается на первой, которая дала ответ.
template<class Test> bool anyAxis(const Vector3 (&axes)[3], const Test& test) {
    return test(axes[0]) || test(axes[1]) || test(axes[2]);
}

} // namespace

// Путь части за кадр: центр масс идёт прямо на delta, поворот — нормированная интерполяция кватерниона от
// единицы до turn. Точка на расстоянии r от центра масс на доле пути t отходит от отрезка между своими
// концами на r (1 − cos(θ/2)) (1 − u²) / √(1 + u² tg²(θ/4)), где θ — угол поворота и u = 2t − 1. С плечом
// lever вместо r это не больше bend, поэтому зазор вдоль неподвижной оси не меньше линейного между концами
// пути минус bend.
struct ContactSearch::Sweep {
    const PlacedPart& part;
    const Body& proxy;
    Vector3 delta;                                             // сдвиг центра масс, м
    Quaternion turn;                                           // кратчайший поворот
    Real otherReach = 0;                                       // м: сдвиг точек препятствия от его поворота за кадр
    Real chord = 2 * Vector3{turn.x, turn.y, turn.z}.length(); // 2 sin(θ/2): поворот сдвигает точку не дальше chord · r
    Real lever = leverOf(part, proxy, turn);                   // м
    Vector3 swing = turn.rotate(part.arm) - part.arm;          // сдвиг центра части от поворота, м
    Vector3 shift = delta + swing;                             // сдвиг центра части, м
    Real bend = lever * (1 - turn.w + kTurnError);             // м: наибольший отход от прямой между концами пути
    Vector3 ends[3] = {turn.rotate(part.axes[0]), turn.rotate(part.axes[1]), turn.rotate(part.axes[2])}; // оси в конце

    // Тот же путь против препятствия, которое само движется: быстрое тело неподвижным не считается, и часть идёт
    // относительно него.
    Sweep relativeTo(const BodyMove& obstacle) const {
        Sweep relative = *this;
        relative.delta = delta - obstacle.delta;
        relative.shift = relative.delta + swing;
        relative.otherReach = obstacle.turnReach;
        return relative;
    }

    // Пара держится сама: за кадр часть сдвинется меньше thickness, м (насквозь не пройти), и в начале пути она уже
    // ближе kSpeculativeDistance к other (касание с настоящими гранями и рёбрами, а не издали).
    bool isHeld(const Body& other, Real thickness) const {
        if (shift.length() > thickness) return false;
        const ClosestPoints gap = closestPoints(*other.shape, other.shapePose(), *proxy.shape, pose(0));
        return gap.coresOverlap || gap.distance <= kSpeculativeDistance;
    }

    // Части за кадр не сойдутся ближе target, м: шары, охватывающие обе, расходятся шире всего пути. Центр части
    // идёт не дальше relativeShift от прямой и отходит от неё не больше bend, точки препятствия — не дальше
    // obstacleReach от поворота; запас kLinearSlop — на ошибку округления.
    bool isApartThroughout(const PlacedPart& other, const Body& otherProxy, Real target, Real relativeShift,
                           Real obstacleReach) const {
        const Real radii = part.boundingRadius + rounding(part, proxy) + other.boundingRadius +
                           rounding(other, otherProxy);
        const Real apart = (part.centre - other.centre).length() - relativeShift - bend - obstacleReach - radii;
        return apart > target + kReached + kLinearSlop;
    }

    // Поза части на доле t пути.
    Transform pose(Real t) const {
        const Quaternion turned = Quaternion{1 + t * (turn.w - 1), t * turn.x, t * turn.y, t * turn.z}.unit();
        return {part.centre - part.arm + t * delta + turned.rotate(part.arm), turned * proxy.orientation};
    }

    // Рамка всего пути: от рамки в начале до рамки в конце, с запасом на отход от прямой и скругление.
    Bounds bounds() const {
        const Real around = bend + kLinearSlop + rounding(part, proxy);
        const auto frame = [&](Vector3 centre, const Vector3(&axes)[3]) {
            const Vector3 pad = part.boundsHalfExtents(axes) + Vector3{around, around, around};
            return Bounds{centre - pad, centre + pad};
        };
        return enclosing(frame(part.centre, part.axes), frame(part.centre + shift, ends));
    }

    // Доля пути, раньше которой часть не подойдёт к другой, other, ближе target, м. Любая ось, разделяющая части
    // в начале пути, даёт такую долю: зазор вдоль неё меняется линейно. Берётся наибольшая по осям граней обеих
    // частей, у круглых тел — по линии центров. Нуль — ни одна ось части не разделяет; не меньше limit — путь
    // до limit свободен. Вдоль грани, у которой часть уже стоит и под которую не уйдёт глубже kLinearSlop,
    // удара нет: следующий треугольник пола — опора.
    Real freeShare(const PlacedPart& other, const Body& otherProxy, Real target, Real limit) const {
        const Vector3 offset = part.centre - other.centre;
        Real share = 0;
        const auto along = [&](Vector3 n) { // ответ true: доля уже не меньше limit, остальные оси не нужны
            if (offset.dot(n) < 0) n = -n;
            const Real centreGap = offset.dot(n) -
                                   (other.isBox() ? other.reach(other.axes, n) : supportReach(otherProxy, n)) - bend -
                                   otherReach;
            const Real startGap = centreGap - (part.isBox() ? part.reach(part.axes, n) : supportReach(proxy, -n));
            if (startGap < -kLinearSlop) return false; // в начале пути ось части не разделяет
            const Real endGap = centreGap + shift.dot(n) -
                                (part.isBox() ? part.reach(ends, n) : supportReach(proxy, -turn.rotateInverse(n)));
            if (startGap <= kSpeculativeDistance && endGap >= -kLinearSlop)
                share = 1; // часть стоит у грани и глубже не уйдёт
            else if (startGap - target > kReached)
                share = std::max(share, endGap > target ? Real(1) : (startGap - target) / (startGap - endGap));
            return share >= limit;
        };
        const auto alongFaces = [&](const ConvexHull& hull) {
            const auto& faces = hull.faces();
            const size_t first = hull.outerFace < 0 ? 0 : size_t(hull.outerFace);
            const size_t end = hull.outerFace < 0 ? faces.size() : first + 1;
            for (size_t f = first; f < end; ++f)
                if (along(other.toWorldAxes(faces[f].normal))) return true;
            return false;
        };

        const ConvexHull* hull = other.isBox() ? nullptr : otherProxy.shape->hull();
        if (other.isBox() && anyAxis(other.axes, along)) return share;
        if (hull && alongFaces(*hull)) return share;
        if (part.isBox() && anyAxis(part.axes, along)) return share;
        if (part.isBox() && other.isBox())
            anyAxis(ends, along);
        else if (offset.lengthSquare() > 0)
            along((1 / offset.length()) * offset);
        return share;
    }

    // Консервативное продвижение: доля пути, на которой форма moving в позе poseAt(t) подойдёт к other на target, м.
    // Нуль — она ближе уже в начале пути, limit — не подойдёт. Вдоль нормали n ближайших точек расстояние за единицу
    // доли сокращается не больше чем на approach = −n · delta + ω r, поэтому по доле можно пройти
    // (distance − target) / approach. У нормированной интерполяции ω = 4 sin(θ/2) / (1 + cos(θ/2)), r — плечо arm, м.
    // Поворот быстрого препятствия сближает не больше чем вдвое его сдвиг точек otherReach: 1 + cos(θ/2) ≥ 1.
    template<class PoseAt> Real advance(const Body& other, const ConvexShape& moving, const PoseAt& poseAt, Real arm,
                                        Real target, Real from, Real limit) const {
        const Real rotation = 2 * chord / (1 + turn.w) * arm + 2 * otherReach;
        Real t = from;
        for (int i = 0; i < kMaxAdvances; ++i) {
            const ClosestPoints gap = closestPoints(*other.shape, other.shapePose(), moving, poseAt(t));
            if (gap.coresOverlap || gap.distance <= target + kReached) return t;

            const Real approach = rotation - gap.normal.dot(delta);
            if (approach <= 0) return limit;
            t += (gap.distance - target) / approach;
            if (t >= limit) return limit;
        }
        return limit;
    }

    // Доля пути, на которой центр части подойдёт к other ближе reach, м; limit — не подойдёт. Точка в центре от
    // поворота части не зависит, поэтому касающееся тело, которое решатель закрутил, вдоль препятствия идёт
    // свободно, а вглубь — нет. У точки, уже ближе reach, путь не режется.
    Real coreHit(const Body& other, Real reach, Real limit) const {
        static const Body point = Body::sphere(kReached, 1);
        const auto centreAt = [&](Real t) { return Transform{pose(t).position, {}}; };
        const Real share = advance(other, *point.shape, centreAt, part.arm.length(), reach, 0, limit);
        return share > 0 ? share : limit;
    }

    // Доля пути до касания с other, не меньше from; limit — касания нет. Если часть рядом уже в начале пути,
    // поверхность путь не укорачивает: это дело решателя, но центр части от препятствия не уйдёт глубже coreReach.
    Real firstHit(const Body& other, Real target, Real from, Real limit, Real coreReach) const {
        const Real share = advance(other, *proxy.shape, [&](Real t) { return pose(t); }, lever, target, from, limit);
        return share > 0 ? share : coreHit(other, coreReach, limit);
    }
};

ContactSearch::Obstacle ContactSearch::obstacle(int body, Vector3 move) const {
    const PartPlacement& placement = m_placement;
    const int first = placement.firstPart[size_t(body)];
    if (first == placement.firstPart[size_t(body) + 1]) return Obstacle::None;
    if (placement.contactProperties[first].isStatic)
        return placement.parts[first].isFixed ? Obstacle::Fixed : Obstacle::None;

    const Real limit = kFastShare * placement.bodyExtents[size_t(body)].inscribedRadius;
    return move.lengthSquare() <= limit * limit ? Obstacle::Slow : Obstacle::Fast;
}

ContactSearch::BodyMove ContactSearch::moveOf(int body, const Body& at, Vector3 delta, Quaternion turn) const {
    const PartPlacement& placement = m_placement;
    if (placement.firstPart[size_t(body)] == placement.firstPart[size_t(body) + 1]) return {delta, 0};
    return {delta, placement.rotationShiftOf(body, at, {2 * turn.x, 2 * turn.y, 2 * turn.z})};
}

bool ContactSearch::isFast(int body, const BodyMove& move) const {
    const PartPlacement& placement = m_placement;
    const int first = placement.firstPart[size_t(body)];
    if (first == placement.firstPart[size_t(body) + 1]) return false;
    const PlacedPart& expected = placement.parts[first];
    // Касания найдены для движения по скорости начала кадра с запасом kSpeculativeDistance на пару, то есть по половине
    // на тело. Тело, которое удар увёл от этого движения дальше, могло встретить соседа, касания с которым нет: куб
    // отскочил от стопки, и его вбил обратно куб, упавший сверху.
    const Real strayed = (move.delta - expected.shift).length() +
                         std::max(Real(0), move.turnReach - expected.rotationShift);
    return expected.isFast || strayed > kSpeculativeDistance / 2 ||
           move.delta.length() + move.turnReach > kFastShare * placement.bodyExtents[size_t(body)].inscribedRadius;
}

// Мешает ли часть obstaclePart пути тела body, которое идёт как seen; thickness — меньшая толщина пары. Касающихся
// ведёт решатель: ведро, которое тянут вдоль соседнего, путь не укорачивает. То же у быстрого препятствия, если пара
// держится сама (Sweep::isHeld): звенья раскачанной цепи идут почти вместе, и срезанный ход всей цепи давал подъём
// энергии. И у составных: часть и препятствие останавливаются каждая на своей доле кадра, и стенка ведра уходила
// сквозь стенку соседнего.
bool ContactSearch::obstructs(int obstaclePart, int body, const Obstacles& obstacles, const Sweep& seen,
                              Real thickness) const {
    const PartPlacement& placement = m_placement;
    const int owner = placement.owners[obstaclePart].first;
    if (owner == body || obstacles.kindOfBody[owner] == Obstacle::None) return false;
    if (obstacles.isOneMechanism(owner, body)) return false;

    const int lowerBody = std::min(body, owner);
    const int upperBody = std::max(body, owner);
    const Obstacle kind = obstacles.kindOfBody[owner];
    if (kind != Obstacle::Fixed && obstacles.hasContactBetween(lowerBody, upperBody) &&
        (kind == Obstacle::Slow || seen.part.compound || placement.parts[obstaclePart].compound ||
         seen.isHeld(placement.proxies[obstaclePart], thickness)))
        return false;

    const CollisionFilter& movingFilter = placement.contactProperties[placement.firstPart[size_t(body)]].filter;
    return touches(placement.contactProperties[obstaclePart].filter, movingFilter) &&
           (m_jointed.empty() ||
            !std::binary_search(m_jointed.begin(), m_jointed.end(), std::make_pair(lowerBody, upperBody)));
}

Real ContactSearch::sweepFraction(int body, Vector3 delta, Quaternion turn, const Obstacles& obstacles) const {
    const PartPlacement& placement = m_placement;
    if (turn.w < 0) turn = {-turn.w, -turn.x, -turn.y, -turn.z};

    Real limit = 1;
    for (int k = placement.firstPart[size_t(body)]; k < placement.firstPart[size_t(body) + 1]; ++k) {
        const PlacedPart& part = placement.parts[k];
        if (!part.isBox() && !placement.proxies[k].shape) continue;

        // Быстрым оказалось тело целиком; часть составного тела, которая сама идёт медленно, не проверяется.
        const Sweep sweep{part, placement.proxies[k], delta, turn};
        const bool isPartSlow = part.compound && sweep.shift.length() + sweep.chord * part.boundingRadius <=
                                                     kFastShare * placement.shapes[k].inscribedRadius;
        if (isPartSlow) continue;

        placement.tree.query(sweep.bounds(), obstacles.branches, [&](int obstaclePart) {
            const int owner = placement.owners[obstaclePart].first;
            const bool isFastOwner = obstacles.kindOfBody[owner] == Obstacle::Fast;
            const PlacedPart& still = placement.parts[obstaclePart];
            const Body& stillProxy = placement.proxies[obstaclePart];
            // Зазор между поверхностями, на котором путь кончается: kLinearSlop за вычетом радиусов скругления,
            // но не меньше −kLinearSlop.
            const Real target = std::max(kLinearSlop - rounding(still, stillProxy) - rounding(part, sweep.proxy),
                                         -kLinearSlop);
            const BodyMove moved = isFastOwner ? obstacles.moveOfBody[owner] : BodyMove{};
            const Real relativeShift = (sweep.shift - moved.delta).length();
            if (sweep.isApartThroughout(still, stillProxy, target, relativeShift, moved.turnReach)) return;

            const Sweep seen = isFastOwner ? sweep.relativeTo(moved) : sweep;
            const Real thickness =
                2 * std::min(placement.shapes[k].inscribedRadius, placement.shapes[obstaclePart].inscribedRadius);
            if (!obstructs(obstaclePart, body, obstacles, seen, thickness)) return;
            const Real share = seen.freeShare(still, stillProxy, target, limit);
            const Real coreReach = kFastShare * placement.shapes[k].inscribedRadius;
            if (share < limit) limit = seen.firstHit(stillProxy, target, share, limit, coreReach);
        });
    }
    return limit;
}

} // namespace kp
