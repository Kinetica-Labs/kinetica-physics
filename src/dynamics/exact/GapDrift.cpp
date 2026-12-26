#include "GapDrift.hpp"

#include "collision/narrowphase/ClosestPoints.hpp"
#include "ContactLever.hpp"

#include <algorithm>

namespace kp {
namespace {

// путь точки касания, доля меньшего тела, дальше которого это другое место, и его дело решит удар
constexpr Real kSamePlace = Real(0.25);

// Уход зазора за отрезок, ниже которого силы опоры найдены, м, и сколько раз они уточняются ради него.
constexpr Real kGapResolved = Real(1e-10);
constexpr int kMaxGapPasses = 8;
// доля, на которую плечо силы вправе измениться за отрезок: сама сила на нём постоянна
constexpr Real kMaxLeverChange = Real(0.25);

struct Gap {
    Real size;
    Vector3 point;
};

// Зазор двух тел и точка касания. Вошедшие ядра GJK не различает: тело b
// поднимается вдоль normal, пока не выйдет, и подъём вычитается.
Gap gapBetween(const Body& a, const Body& b, Vector3 normal) {
    Transform pose = b.shapePose();
    ClosestPoints now = closestPoints(*a.shape, a.shapePose(), *b.shape, pose);
    Real raised = 0;
    while (now.coresOverlap && raised < b.shape->boundingRadius()) {
        raised = raised > 0 ? 4 * raised : 4 * kContactDistance;
        pose.position = b.position + raised * normal;
        now = closestPoints(*a.shape, a.shapePose(), *b.shape, pose);
    }
    return {now.distance - raised * normal.dot(now.normal), Real(0.5) * (now.onA + now.onB)};
}

// На какую долю изменилось за отрезок плечо точки касания: сила на отрезке постоянна.
Real leverTurn(const Body& start, const Body& end, Vector3 was, Vector3 now) {
    const Vector3 lever = was - start.position;
    return start.hasInfiniteMass() ? Real(0) : (now - end.position - lever).length() / lever.length();
}

// Производная скорости тела в точке point, которая сама движется со
// скоростью travel, без сил: ω × (travel − v) + α × r.
Vector3 freeAcceleration(const Body& body, Vector3 point, Vector3 travel) {
    const Vector3 w = body.angularVelocity();
    const Vector3 rate = body.hasInfiniteMass() ? Vector3{} : body.inverseInertiaTimes(body.angularMomentum.cross(w));
    return w.cross(travel - body.linearVelocity()) + rate.cross(point - body.position);
}

// Точка, на которой пара стоит: последняя из давящих, а если не давит ни одна — самая глубокая из касающихся.
struct Bearing {
    size_t row;
    int pushing; // сколько точек пары давит
};

Bearing bearingOf(const ContactRows::Pair& pair, const StepArray<ContactRows::Row>& rows,
                  const ContactForces& forces) {
    Bearing bearing{pair.last, 0};
    for (size_t i = pair.first; i < pair.last; ++i) {
        const auto found = forces.find(rows[i].key);
        if (found != forces.end() && found->second.normal > 0) {
            ++bearing.pushing;
            bearing.row = i;
        } else if (bearing.pushing == 0 && rows[i].touching) {
            const bool isFirst = bearing.row == pair.last;
            if (isFirst || rows[i].separation < rows[bearing.row].separation) bearing.row = i;
        }
    }
    return bearing;
}

} // namespace

bool hasCurvedGap(const ContactPair& pair, const std::vector<Body>& bodies) {
    const Body a = bodies[pair.a].part(pair.partA);
    const Body b = bodies[pair.b].part(pair.partB);
    return !(a.shape->hull() && b.shape->hull()) && normalIsSmooth(pair.manifold, a, b);
}

// При постоянных силах φ(h) = φ₀ + h s + ½ h² d, s — средняя скорость
// зазора по силам: d — всё, чего силы не видят, кривизна и повороты.
MissedGap measureDrift(ContactRows& state, const std::vector<Body>& middle, const std::vector<Body>& end,
                       const ContactForces& forces, Real h) {
    MissedGap missed;
    StepArray<ContactRows::Row>& rows = state.rows;
    for (ContactRows::Pair& pair : state.pairs) {
        const Bearing bearing = bearingOf(pair, rows, forces);
        if (!pair.curved || bearing.row == pair.last || bearing.pushing > 1) continue;

        const ContactRows::Row& row = rows[bearing.row];
        const Body& a = middle[pair.a];
        const Body& b = middle[pair.b];
        const Body startA = a.part(row.key.partA);
        const Body startB = b.part(row.key.partB);

        const Gap was = gapBetween(startA, startB, row.normal);
        const Gap gap = gapBetween(end[pair.a].part(row.key.partA), end[pair.b].part(row.key.partB), row.normal);
        const Real reach = kSamePlace * std::min(startA.shape->boundingRadius(), startB.shape->boundingRadius());
        const Real gone = gap.size - was.size;
        const bool elsewhere = (was.point - row.point).length() > reach || (gap.point - was.point).length() > reach;
        const Real speed = row.normal.dot(pointVelocity(b, row.point) - pointVelocity(a, row.point));
        const Real change = 2 * (gone / h - speed) / h - row.drift;

        // Ближайшее место стало другим: туда долетело соседнее ребро, и
        // это дело удара, — или сила велика, и тела разошлись.
        if (elsewhere && (gone < 0 || change < 0)) continue;

        missed.gap = std::max(missed.gap, bearing.pushing ? abs(gone) : -gone);
        if (bearing.pushing)
            missed.lever = std::max({missed.lever, leverTurn(a, end[pair.a], was.point, gap.point),
                                     leverTurn(b, end[pair.b], was.point, gap.point)});

        for (size_t i = pair.first; i < pair.last; ++i) rows[i].drift += change;
        const Vector3 travel = (1 / h) * (gap.point - was.point);
        const Vector3 sliding = freeAcceleration(b, pair.centre, travel) - freeAcceleration(a, pair.centre, travel);
        pair.drift[0] = pair.tangent1.dot(sliding);
        pair.drift[1] = pair.tangent2.dot(sliding);
    }
    return missed;
}

GapFit::Verdict GapFit::judge(MissedGap now) {
    if (now.gap < kGapResolved) return now.lever <= kMaxLeverChange ? Verdict::Found : Verdict::TooLong;
    // первый промах — по формулам, со вторым его сравнивать нельзя
    const bool stuck = m_passes > 1 && now.gap > m_missed / 2;
    m_missed = now.gap;
    return stuck ? Verdict::TooLong : m_passes++ < kMaxGapPasses ? Verdict::Again : Verdict::Found;
}

} // namespace kp
