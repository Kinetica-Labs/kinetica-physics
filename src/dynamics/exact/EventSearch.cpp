#include "EventSearch.hpp"

#include "collision/narrowphase/ClosestPoints.hpp"
#include "collision/narrowphase/TimeOfImpact.hpp"
#include "collision/shapes/ConvexHull.hpp"
#include "collision/shapes/Cylinder.hpp"
#include "dynamics/Integrator.hpp"
#include "joints/SingleFreedomJoint.hpp"
#include "memory/StepMemory.hpp"

#include <algorithm>
#include <limits>

namespace kp {
namespace {

// Сколько шагов делает продвижение к моменту удара, прежде чем уступить поиску с доказанной
// границей (TimeOfImpact.hpp).
constexpr int kAdvancePatience = 48;
constexpr Real kLeastDirection = Real(1e-6); // длина вектора: у более короткого направления нет

// Когда у касающейся пары коснётся ещё одна точка. Расстояние между такими телами нулевое и о
// новых точках ничего не говорит, поэтому за каждой точкой многообразия, которая ещё не в полосе
// касания, слежение отдельное. Такая точка — вершина одного тела над гранью другого; зазор —
// расстояние от вершины до плоскости грани, и обе движутся вместе со своими телами.
// bodiesAt(t) — оба тела через время t; возвращает момент касания или horizon.
template<class BodiesAt> Real nextPointContact(const ContactPair& pair, const Body& a, const Body& b,
                                               BodiesAt&& bodiesAt, Real closingSpeed, Real horizon) {
    const ContactManifold& manifold = pair.manifold;
    const Vector3 localNormal = (manifold.faceOnB ? b : a).shapePose().localDirection(manifold.normal);
    for (int i = 0; i < manifold.count; ++i) {
        if (manifold.points[i].separation <= kContactDistance) continue;
        const Vector3 localA = a.shapePose().localPoint(manifold.points[i].onA);
        const Vector3 localB = b.shapePose().localPoint(manifold.points[i].onB);
        const auto gapAt = [&](Real t) {
            const auto [at, bt] = bodiesAt(t);
            const Vector3 normal = (manifold.faceOnB ? bt : at).shapePose().direction(localNormal);
            return normal.dot(bt.shapePose().point(localB) - at.shapePose().point(localA));
        };
        // У круглых форм зазор точки меряется между поверхностями вдоль своей нормали и с этим
        // зазором может расходиться: точка «ещё не касается», а здесь зазор уже в полосе. Следить за
        // такой точкой нечем — слежение каждый раз отвечало бы «касание сейчас», и шаг вставал
        // (две капсулы в куче тел). Перекрытия у неё не допустит поиск по истинному расстоянию.
        if (gapAt(0) <= kContactDistance) continue;
        horizon = std::min(horizon, timeOfImpact(gapAt, closingSpeed, horizon, kContactDistance));
    }
    return horizon;
}

// Границы движения тела на отрезке. Силы на отрезке постоянны, поэтому импульсы линейны по
// времени, а их величины не больше, чем в начале отрезка или в его конце.
struct MotionBounds {
    Vector3 acceleration; // ускорение центра масс, постоянное
    Real speed = 0;       // |v| не больше
    Real spin = 0;        // |ω| не больше, см. spinBound
    Real spinUp = 0;      // |dω/dt| не больше: dω/dt = I⁻¹ (τ − ω × L)
    Real radius = 0;      // охватывающий радиус
};

// Наибольшая угловая скорость тела, если квадрат его момента импульса не больше momentum², а
// удвоенная энергия вращения не больше twiceEnergy. В осях тела ω_k = L_k / I_k; для x_k = L_k²
// это наибольшее значение Σ x_k / I_k² при x >= 0, Σ x_k <= L², Σ x_k / I_k <= 2T — линейная
// задача, её ответ лежит в вершине многогранника условий. Одного момента импульса мало: у
// стержня он дал бы скорость «вокруг длинной оси» в сотню раз больше настоящей, и только энергия
// говорит, что стержень кувыркается, а не вертится вокруг оси.
Real spinBound(Vector3 inverse, Real momentumSquared, Real twiceEnergy) {
    const Real j[3] = {inverse.x, inverse.y, inverse.z};
    Real best = 0;
    for (int i = 0; i < 3; ++i) {
        best = std::max(best, j[i] * j[i] * std::min(momentumSquared, twiceEnergy / j[i]));
        for (int k = i + 1; k < 3; ++k) {
            if (j[i] == j[k]) continue;
            const Real xi = (twiceEnergy - j[k] * momentumSquared) / (j[i] - j[k]);
            const Real xk = momentumSquared - xi;
            if (xi >= 0 && xk >= 0) best = std::max(best, j[i] * j[i] * xi + j[k] * j[k] * xk);
        }
    }
    return sqrt(best);
}

MotionBounds motionBounds(const Body& body, Vector3 force, Vector3 torque, Real h) {
    MotionBounds bounds;
    bounds.radius = body.boundingRadius();
    if (body.hasInfiniteMass()) {
        // скорости постоянны: ускорений нет
        if (isDriven(body)) {
            bounds.speed = body.drivenVelocity.length();
            bounds.spin = body.drivenSpin.length();
        }
        return bounds;
    }
    Body later = body;
    integrateMomentum(later, force, torque, h);
    const Vector3 inverse = body.mass.inverseInertia;
    const Real stiffest = std::max({inverse.x, inverse.y, inverse.z});
    const Real momentum = std::max(body.angularMomentum.length(), later.angularMomentum.length());
    bounds.acceleration = body.mass.inverseMass * force;
    bounds.speed = std::max(body.linearVelocity().length(), later.linearVelocity().length());
    // Энергия вращения растёт не быстрее мощности момента сил: dT/dt = τ·ω <= |τ| |ω|.
    const Real twiceEnergy = body.angularMomentum.dot(body.angularVelocity()) +
                             2 * torque.length() * stiffest * momentum * h;
    bounds.spin = spinBound(inverse, momentum * momentum, twiceEnergy);
    bounds.spinUp = stiffest * (bounds.spin * momentum + torque.length());
    return bounds;
}

// Верхняя граница второй производной зазора вдоль направления n, неподвижного в осях тела frame.
// В этих осях точки frame стоят, а точка q другого тела движется с ускорением
//   R_fᵀ (b̈ − ẍ_f − α_f × ρ − 2 ω_f × (ḃ − ẋ_f) + ω_f × (ω_f × ρ)),   ρ = b − x_f,
// где b̈ = ẍ_m + α_m × r + ω_m × (ω_m × r). Разность ускорений центров постоянна; если frame не
// вращается, направление n неподвижно, и от неё нужна только составляющая вдоль n, причём только
// раскрывающая зазор: прогиб ниже хорды даёт положительная вторая производная. reach — наибольшее
// расстояние от центра frame до точек другого тела.
Real gapCurvature(const MotionBounds& frame, const MotionBounds& moving, Vector3 n, Vector3 opening, Real reach) {
    const Real centres = frame.spin == 0 && frame.spinUp == 0 ? std::max(Real(0), n.dot(opening)) : opening.length();
    return centres + (moving.spinUp + moving.spin * moving.spin) * moving.radius +
           (frame.spinUp + frame.spin * frame.spin) * reach +
           2 * frame.spin * (frame.speed + moving.speed + moving.spin * moving.radius);
}

// Расстояние между телами и направление, зазор вдоль которого к нему ближе всего.
//
// Зазор вдоль направления — нижняя граница расстояния, и точна она только вдоль истинной нормали.
// Нормаль из ближайших точек у почти касающихся тел шумит: это направление вектора длиной в
// микроны. У длинного тела шум в тысячные радиана стоит десятых долей миллиметра: опорная
// плоскость упирается в дальний край цилиндра. У острой кромки и ребра нормали нет вовсе —
// годится любое направление между нормалями двух поверхностей, которые в них сходятся. Поэтому
// к найденной нормали примеряются естественные направления самих тел — ось цилиндра и его радиус
// в сторону второго тела, нормали двух граней многогранника, ближайших к найденной нормали, —
// и берётся то, вдоль которого зазор наибольший. Любое направление даёт верную нижнюю границу,
// так что выбор лучшего её только уточняет.
struct Anchor {
    Vector3 normal;
    Real gap;      // зазор вдоль normal: нижняя граница расстояния
    Real distance; // само расстояние со знаком
};

Anchor anchorOf(const Body& a, const Body& b) {
    const Separation separation = separationOf(a, b);
    Anchor best{separation.normal, gapAlong(a, b, separation.normal), separation.distance};
    const auto consider = [&](Vector3 direction) {
        const Real size = direction.length();
        if (size < kLeastDirection) return;
        const Vector3 unit = (1 / size) * direction;
        const Real gap = gapAlong(a, b, unit);
        if (gap > best.gap) {
            best.normal = unit;
            best.gap = gap;
        }
    };
    const Vector3 found = separation.normal;
    for (const Body* body : {&a, &b}) {
        const Real outward = body == &a ? Real(1) : Real(-1); // found направлена от a к b
        if (dynamic_cast<const Cylinder*>(body->shape.get())) {
            const Vector3 axis = body->shapePose().direction({0, 1, 0});
            const Real along = found.dot(axis);
            consider(found - along * axis);                    // по радиусу
            consider((along > 0 ? Real(1) : Real(-1)) * axis); // по оси
        } else if (const ConvexHull* hull = body->shape->hull()) {
            const Vector3 local = body->shapePose().localDirection(outward * found);
            const ConvexHull::Face *first = nullptr, *second = nullptr;
            for (const ConvexHull::Face& face : hull->faces()) {
                if (!first || face.normal.dot(local) > first->normal.dot(local)) {
                    second = first;
                    first = &face;
                } else if (!second || face.normal.dot(local) > second->normal.dot(local))
                    second = &face;
            }
            for (const ConvexHull::Face* face : {first, second})
                if (face) consider(outward * body->shapePose().direction(face->normal));
        }
    }
    return best;
}

// Когда касающаяся пара начнёт входить друг в друга. Тела, коснувшись углом или ребром,
// проворачиваются вокруг точки касания и сходятся там, где точек контакта ещё нет. Расстояние
// между ними всё это время близко к нулю, и безопасных шагов «расстояние, делённое на скорость»
// оно не даёт. Но зазор вдоль направления n(t) — наименьшее из гладких функций времени (по одной
// на пару точек), вторая производная которых не больше M. На участке длины Δ такая функция не
// опускается ниже меньшего из своих значений на концах больше чем на M Δ² / 8,
// а расстояние со знаком не меньше зазора вдоль любого направления.
// Поэтому участок заверен, если зазор на обоих его концах не ниже порога, а за вычетом прогиба —
// не ниже порога больше чем на допуск kOverlap. Чем дальше тела от порога, тем длиннее участок.
//
// Участок заверяет любая из четырёх проверок:
//   — зазор вдоль направления, неподвижного в осях тела a или тела b: годится, когда тела
//     касаются гранью одного из них;
//   — зазор вдоль направления, поворачивающегося от нормали в начале участка к нормали в его
//     конце: годится и когда нормаль не закреплена ни в одном теле (ребро о ребро, качение); его
//     кривизна включает поворот нормали на угол φ за участок:
//     M = 3,2 (φ/Δ)² D + 2,08 (φ/Δ) V + A;
//   — само расстояние: оно меняется не быстрее наибольшей скорости сближения точек V,
//     поэтому между концами участка оно не ниже
//     (d₀ + d₁)/2 − V Δ/2. Эта проверка грубая — участки по микросекундам, — но не зависит от
//     того, насколько точна нормаль, и не даёт поиску встать, когда остальные не срабатывают.
// Отрезок проходится такими участками; незаверенный участок делится пополам.
//
// Порог level и допуск allowance задаёт вызывающий. Для касающихся тел порог — минус допуск
// перекрытия: расстояние не должно опуститься ниже него. Если тела уже перекрыты глубже, порог —
// нынешняя глубина плюс допуск: идти в углубление перекрытия нельзя; как только тела разошлись,
// порог возвращается на место. Для тел, которые ещё не коснулись, порог — середина полосы
// касания: поиск останавливается внутри неё.
template<class BodiesAt> class CrossingSearch {
public:
    // bodiesAt(t) — оба тела через время t.
    CrossingSearch(const Body& a, const Body& b, const BodiesAt& bodiesAt, const MotionBounds& boundsA,
                   const MotionBounds& boundsB, Real horizon, Real level, Real allowance)
        : m_bodiesAt(bodiesAt),
          m_boundsA(boundsA),
          m_boundsB(boundsB),
          m_horizon(horizon),
          m_level(level),
          m_allowance(allowance) {
        m_opening = boundsB.acceleration - boundsA.acceleration;
        m_apart = (b.position - a.position).length() + (boundsA.speed + boundsB.speed) * horizon;
        m_extent = m_apart + boundsA.radius + boundsB.radius;
        m_speed = boundsA.speed + boundsA.spin * boundsA.radius + boundsB.speed + boundsB.spin * boundsB.radius;
        m_acceleration = boundsA.acceleration.length() +
                         (boundsA.spinUp + boundsA.spin * boundsA.spin) * boundsA.radius +
                         boundsB.acceleration.length() +
                         (boundsB.spinUp + boundsB.spin * boundsB.spin) * boundsB.radius;
        moveTo(a, b, anchorOf(a, b));
    }

    // Последний заверенный момент или horizon.
    Real run() {
        while (m_time < m_horizon) {
            const Curvatures curvatures = currentCurvatures();
            Real span = longestSpan(curvatures);
            Outcome outcome = Outcome::TooLong;
            while (outcome == Outcome::TooLong) {
                if (m_time + span == m_time) return m_time; // перекрытие начинается сразу: ближе на часах не подойти
                outcome = tryAdvance(span, curvatures);
                span /= 2;
            }
            if (outcome == Outcome::Found) return m_time;
        }
        return m_horizon;
    }

private:
    enum class Outcome { Certified, TooLong, Found };
    // Границы второй производной зазоров вдоль направлений, неподвижных в осях тел a и b.
    struct Curvatures {
        Real alongA, alongB;
    };

    Curvatures currentCurvatures() const {
        const Vector3 directionA = m_a.shapePose().direction(m_inA);
        const Vector3 directionB = m_b.shapePose().direction(m_inB);
        return {gapCurvature(m_boundsA, m_boundsB, directionA, m_opening, m_apart + m_boundsB.radius),
                gapCurvature(m_boundsB, m_boundsA, directionB, m_opening, m_apart + m_boundsA.radius)};
    }

    // Самый длинный участок, который ещё может пройти одну из проверок.
    Real longestSpan(const Curvatures& curvatures) const {
        const Real span = std::max({longestFor(curvatures.alongA, m_gapA), longestFor(curvatures.alongB, m_gapB),
                                    m_isExact ? longestFor(m_acceleration, m_gapA) : Real(0)});
        // Вдоль прежних направлений заверять нечем: решат истинные расстояния.
        if (span == 0) return m_horizon - m_time;
        return std::min(m_horizon - m_time, span);
    }
    Real longestFor(Real curvature, Real gap) const {
        if (gap < m_floor) return 0;
        if (curvature <= 0) return std::numeric_limits<Real>::infinity();
        return Real(0.999) * sqrt(8 * (gap - m_floor + m_allowance) / curvature);
    }

    // Прогиб зазора под хордой не больше M Δ² / 8.
    bool isCertified(Real curvature, Real start, Real end, Real span) const {
        const Real lower = std::min(start, end);
        return lower >= m_floor && lower - curvature * span * span / 8 >= m_floor - m_allowance;
    }

    Outcome tryAdvance(Real span, const Curvatures& curvatures) {
        const auto [a, b] = m_bodiesAt(m_time + span);
        if (advanceAlongOldNormals(a, b, span, curvatures)) return Outcome::Certified;

        // Прежние направления участок не заверили. Истинные расстояния и нормали на его концах.
        if (!m_isExact) moveTo(m_a, m_b, anchorOf(m_a, m_b));
        const Anchor end = anchorOf(a, b);
        if (end.distance < m_floor) {
            // Порог впереди пересечён, а тела уже в четверти допуска от него: событие найдено. Подбираться
            // ближе незачем — это тысячи делений ради долей микрона.
            const bool isNear = m_anchor.distance <= m_floor + m_allowance / 4;
            return isNear ? Outcome::Found : Outcome::TooLong;
        }
        if (!certifiedByTurningNormal(end, span) && !certifiedByDistance(end, span)) return Outcome::TooLong;

        m_time += span;
        moveTo(a, b, end);
        return Outcome::Certified;
    }

    bool advanceAlongOldNormals(const Body& a, const Body& b, Real span, const Curvatures& curvatures) {
        const Real endA = gapAlong(a, b, a.shapePose().direction(m_inA));
        const Real endB = gapAlong(a, b, b.shapePose().direction(m_inB));
        if (!isCertified(curvatures.alongA, m_gapA, endA, span) && !isCertified(curvatures.alongB, m_gapB, endB, span))
            return false;

        m_time += span;
        m_a = a;
        m_b = b;
        m_gapA = endA;
        m_gapB = endB;
        m_isExact = false;
        return true;
    }

    // Направление, поворачивающееся от нормали начала к нормали конца. Угол между ними φ не больше
    // 1,05 sin φ, пока он меньше 0,5 рад.
    bool certifiedByTurningNormal(const Anchor& end, Real span) const {
        const Real turn = Real(1.05) * m_anchor.normal.cross(end.normal).length();
        const Real curvature = (Real(3.2) * turn * turn * m_extent + Real(2.08) * turn * m_speed * span) /
                                   (span * span) +
                               m_acceleration;
        return m_anchor.normal.dot(end.normal) > Real(0.88) && isCertified(curvature, m_anchor.gap, end.gap, span);
    }

    // Само расстояние: между концами участка оно не ниже (d₀ + d₁)/2 − V Δ/2.
    bool certifiedByDistance(const Anchor& end, Real span) const {
        return (m_anchor.distance + end.distance) / 2 - m_speed * span / 2 >= m_floor - m_allowance;
    }

    void moveTo(const Body& a, const Body& b, const Anchor& anchor) {
        m_a = a;
        m_b = b;
        m_anchor = anchor;
        m_isExact = true;
        m_inA = a.shapePose().localDirection(anchor.normal);
        m_inB = b.shapePose().localDirection(anchor.normal);
        m_gapA = m_gapB = anchor.gap;
        m_floor = std::max(m_floor, anchor.distance < m_level ? anchor.distance - m_allowance : m_level);
    }

    const BodiesAt& m_bodiesAt;
    const MotionBounds& m_boundsA;
    const MotionBounds& m_boundsB;
    Real m_horizon, m_level, m_allowance;

    Vector3 m_opening;   // разность ускорений центров
    Real m_apart;        // расстояние между центрами не больше
    // Наибольшие расстояние, скорость и ускорение точки одного тела относительно точки другого.
    Real m_extent, m_speed, m_acceleration;

    // Начало очередного участка: тела, направления в осях каждого тела и зазоры вдоль них.
    Real m_time = 0;
    Body m_a, m_b;
    Vector3 m_inA, m_inB;
    Real m_gapA = 0, m_gapB = 0;
    Anchor m_anchor{};
    bool m_isExact = false; // m_anchor — истинные нормаль и расстояние в этот миг
    Real m_floor = -std::numeric_limits<Real>::infinity();
};

template<class BodiesAt>
Real crossingStart(const Body& a, const Body& b, const BodiesAt& bodiesAt, const MotionBounds& boundsA,
                   const MotionBounds& boundsB, Real horizon, Real level, Real allowance) {
    return CrossingSearch<BodiesAt>(a, b, bodiesAt, boundsA, boundsB, horizon, level, allowance).run();
}

} // namespace

// Наибольший поворот касающихся тел за время t под действием найденных сил. Момент импульса на
// отрезке линеен по времени, поэтому угловая скорость не больше, чем в его начале или в конце.
Real EventSearch::contactTurn(const std::vector<ContactPair>& pairs, const StepArray<Rate>& rates, Real t) const {
    Real turn = 0;
    const auto consider = [&](int id) {
        Body later = m_bodies[size_t(id)];
        integrateMomentum(later, rates[size_t(id)].force, rates[size_t(id)].torque, t);
        turn = std::max(
            turn, t * std::max(m_bodies[size_t(id)].angularVelocity().length(), later.angularVelocity().length()));
    };
    for (const ContactPair& pair : pairs)
        if (pair.inContact()) {
            consider(pair.a);
            consider(pair.b);
        }
    // Силы сочленения на отрезке тоже постоянны, и для провернувшегося тела тоже теряют смысл.
    for (const Joint& joint : m_joints) {
        consider(joint.a);
        consider(joint.b);
    }
    return turn;
}

// Ближайший момент, когда появится новая точка касания: пара ещё не касающихся тел войдёт в
// полосу касания или у касающейся пары коснётся ещё одна точка.
Real EventSearch::earliestImpact(const std::vector<ContactPair>& pairs, const StepArray<Rate>& rates, Real h) const {
    Real earliest = h;
    for (const ContactPair& pair : pairs) earliest = impactOf(pair, rates[pair.a], rates[pair.b], h, earliest);
    return earliest;
}

// Время удара одной пары, если оно раньше earliest; иначе earliest.
Real EventSearch::impactOf(const ContactPair& pair, const Rate& ra, const Rate& rb, Real h, Real earliest) const {
    const Body a = m_bodies[pair.a].part(pair.partA);
    const Body b = m_bodies[pair.b].part(pair.partB);
    // Импульс на отрезке линеен по времени, поэтому скорость тела не больше, чем в начале
    // отрезка или в его конце.
    const auto fastest = [&](const Body& body, const Rate& rate) {
        Body later = body;
        integrateMomentum(later, rate.force, rate.torque, h);
        return std::max(maxPointSpeed(body), maxPointSpeed(later));
    };
    const Real closing = fastest(a, ra) + fastest(b, rb);
    const auto bodiesAt = [&](Real t) {
        return std::make_pair(bodyAfter(a, ra.force, ra.torque, t), bodyAfter(b, rb.force, rb.torque, t));
    };
    if (pair.inContact()) {
        earliest = nextPointContact(pair, a, b, bodiesAt, closing, earliest);
        return crossingStart(a, b, bodiesAt, motionBounds(a, ra.force, ra.torque, h),
                             motionBounds(b, rb.force, rb.torque, h), earliest, -kOverlap, kOverlap);
    }
    const auto distanceAt = [&](Real t) {
        const auto [at, bt] = bodiesAt(t);
        const ClosestPoints gap = closestPoints(*at.shape, at.shapePose(), *bt.shape, bt.shapePose());
        return gap.coresOverlap ? Real(0) : gap.distance;
    };
    // Сначала — продвижение «расстояние, делённое на скорость»: обычно ему хватает десятка
    // шагов. Если тела летят вплотную и быстро вращаются, шаги мельчают до сотых долей
    // радиана поворота; тогда остаток интервала проходит поиск с доказанной границей, которому
    // хватает участка на десятые доли радиана. Он останавливается в середине полосы касания.
    Real reached = -1;
    const Real impact = timeOfImpact(distanceAt, closing, earliest, kContactDistance, kAdvancePatience, &reached);
    if (reached < 0) return std::min(earliest, impact);
    const auto [as, bs] = bodiesAt(reached);
    const auto later = [&](Real t) { return bodiesAt(reached + t); };
    return reached + crossingStart(as, bs, later, motionBounds(a, ra.force, ra.torque, h),
                                   motionBounds(b, rb.force, rb.torque, h), earliest - reached, kContactDistance / 2,
                                   kContactDistance / 4);
}

// Когда сочленение дойдёт до предела хода. Это событие того же рода, что удар: отрезок обрывается
// на нём, и следующий начинается с неупругого удара о предел. Зазор до предела g(t) — гладкая
// функция времени: его скорость не больше W, вторая производная не больше M (обе границы — из
// MotionBounds). Участок от t до t + Δ пройден без события, если
//   Δ <= (g(t) − уровень) / W                          — зазор не успеет закрыться, или
//   min(g(t), g(t + Δ)) − M Δ² / 8 >= уровень          — прогиб между концами не достанет уровня
// Поиск останавливается в середине полосы
// предела; сочленение, которое уже в полосе, держит связь предела, и искать нечего.
//
// Шарнир: g = ±(угол − предел), dg/dt = ±e·(ω_b − ω_a), а
// d²g/dt² = ±((ω_a × e)·ω_b + e·(α_b − α_a)). Ползун: g = ±(e·d − предел), d — от точки
// сочленения тела a до точки тела b; ось e вращается с телом a.
namespace {

// Границы изменения зазора предела хода на отрезке h: |dg/dt| ≤ speed, |d²g/dt²| ≤ curvature.
struct GapBounds {
    Real speed, curvature;
};
GapBounds limitBounds(const Joint& joint, const Body& a, const Body& b, const MotionBounds& ma, const MotionBounds& mb,
                      Real h) {
    const SingleFreedomJoint* freedom = joint.singleFreedom();
    // Наклон у самой оси конуса меняется сколь угодно резко, поэтому граница у него только по скорости.
    if (!freedom) return {ma.spin + mb.spin, std::numeric_limits<Real>::infinity()};
    if (freedom->angular()) return {ma.spin + mb.spin, ma.spinUp + mb.spinUp + ma.spin * mb.spin};
    const Real armA = joint.anchorA.length();
    const Real armB = joint.anchorB.length();
    const Real parting = ma.speed + mb.speed + ma.spin * armA + mb.spin * armB; // |dd/dt|
    const Real apart = (b.shapePose().point(joint.anchorB) - a.shapePose().point(joint.anchorA)).length() + parting * h; // |d|
    return {parting + ma.spin * apart, (mb.acceleration - ma.acceleration).length() +
                                           (ma.spinUp + ma.spin * ma.spin) * (armA + apart) +
                                           (mb.spinUp + mb.spin * mb.spin) * armB + 2 * ma.spin * parting};
}

} // namespace

Real EventSearch::earliestLimit(const StepArray<Rate>& rates, Real h) const {
    constexpr Real level = kLimitBand / 2;
    constexpr Real allowance = kLimitBand / 4;
    Real earliest = h;
    for (const Joint& joint : m_joints) {
        const Body& a = m_bodies[joint.a];
        const Body& b = m_bodies[joint.b];
        const std::optional<LimitGap> limit = joint.limit(a, b);
        if (!limit || limit->gap <= kLimitBand) continue;
        const Rate& ra = rates[joint.a];
        const Rate& rb = rates[joint.b];
        const MotionBounds ma = motionBounds(a, ra.force, ra.torque, h);
        const MotionBounds mb = motionBounds(b, rb.force, rb.torque, h);
        const GapBounds bound = limitBounds(joint, a, b, ma, mb, h);
        const Real speed = bound.speed;
        const Real curvature = bound.curvature;
        const auto gapAt = [&](Real t) {
            return joint.limit(bodyAfter(a, ra.force, ra.torque, t), bodyAfter(b, rb.force, rb.torque, t))->gap;
        };
        Real time = 0;
        while (time < earliest) {
            const Real gap = gapAt(time);
            if (gap <= level + allowance) break;
            const Real room = gap - level;
            // столько зазор заведомо не закроется
            const Real sure = speed > 0 ? (room - allowance / 2) / speed : earliest - time;
            Real span = earliest - time;
            if (curvature > 0) span = std::min(span, sqrt(4 * room / curvature));
            while (span > sure && std::min(gap, gapAt(time + span)) - curvature * span * span / 8 < level) span /= 2;
            span = std::max(span, std::min(sure, earliest - time));
            if (time + span == time) break;
            time += span;
        }
        earliest = std::min(earliest, time);
    }
    return earliest;
}

} // namespace kp
