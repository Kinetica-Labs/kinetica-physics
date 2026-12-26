#pragma once
// Словарь точного решателя: действия над площадкой и телом острова, нужные всем файлам папки. Матрица J
// переводит скорости тел в скорости точек, а транспонированная Jᵀ — импульсы точек в импульсы тел:
//
//   u = J v + b           — скорость точек вдоль осей площадки, м/с;
//   Δv = M⁻¹ Jᵀ Δλ        — что телам дают импульсы точек.
//
// Закон Кулона — проекция на разрешённые силы: λ = P_K(λ₀ − ρ u). Здесь эта проекция, её производная и мера
// того, насколько нынешние импульсы закону не отвечают. Всё это встраивается в циклы, поэтому лежит в заголовке.

#include "ConeSystem.hpp"

namespace kp {

// Мягкость ε = m / ρ — доля импульса, до которой решение не дотягивает до жёсткого ответа (m — масса точки,
// ρ — её жёсткость в круге, кг). Держащая точка, у которой импульс вырос от λ₀ до λ, ползёт со скоростью
// ε (λ − λ₀) / m.
constexpr Real kRestSoftness = Real(1e-6);   // покой: почти жёстко
constexpr Real kImpactSoftness = Real(1e-2); // удар: самая мягкая, мягче круги не берутся

// Доля скорости, которую телу за подшаг дают силы или импульсы касаний: открытая точка, сближающаяся медленнее,
// остаётся открытой.
constexpr Real kTouchTolerance = Real(1e-6);

// Скорость или импульс тела: линейная и угловая части складываются порознь.
inline ConeSystem::Twist operator+(const ConeSystem::Twist& a, const ConeSystem::Twist& b) {
    return {a.linear + b.linear, a.angular + b.angular};
}
inline ConeSystem::Twist operator-(const ConeSystem::Twist& a, const ConeSystem::Twist& b) {
    return {a.linear - b.linear, a.angular - b.angular};
}
inline ConeSystem::Twist operator*(Lanes scale, const ConeSystem::Twist& a) {
    return {scale * a.linear, scale * a.angular};
}
inline Real dot(const ConeSystem::Twist& a, const ConeSystem::Twist& b) {
    return sum(a.linear * b.linear + a.angular * b.angular);
}

// Импульс тела при скорости v: M v, Н·с.
inline ConeSystem::Twist momentum(const ConeBody& body, const ConeSystem::Twist& v) {
    return {all(body.mass) * v.linear, combineRows(body.inertia, v.angular)};
}

// Скорость, которую телу дал бы импульс p: M⁻¹ p, м/с.
inline ConeSystem::Twist velocityFromMomentum(const ConeBody& body, const ConeSystem::Twist& p) {
    return {all(body.inverseMass) * p.linear, combineRows(body.inverseInertia, p.angular)};
}

// Множитель затухания за долю share подшага, если за целый подшаг он damp = 1 / (1 + h c).
inline Lanes dampingOverShare(Lanes damp, Real share) { return share == 1 ? damp : 1 / (1 + share * (1 / damp - 1)); }

// Скорость тела после толчка в долю share подшага, если касаний нет: v ← v / (1 + share h c) + share · gain.
inline ConeSystem::Twist freeFlightVelocity(const ConeBody& body, Real share) {
    return {dampingOverShare(body.damp.linear, share) * body.velocity.linear + share * body.gain.linear,
            dampingOverShare(body.damp.angular, share) * body.velocity.angular + share * body.gain.angular};
}

// Вектор точек: из осей мира — в оси своей площадки (нормаль и две касательные) и обратно.
inline Lanes3 toAxes(const ConePatch& patch, const Lanes3& world) {
    return {dot(patch.axes[0], world), dot(patch.axes[1], world), dot(patch.axes[2], world)};
}
inline Lanes3 toWorld(const ConePatch& patch, const Lanes3& axes) {
    return axes.x * patch.axes[0] + axes.y * patch.axes[1] + axes.z * patch.axes[2];
}

// Квадрат касательной части: векторы точек записаны в осях площадки, и x — вдоль нормали.
inline Lanes tangentSquared(const Lanes3& v) { return v.y * v.y + v.z * v.z; }

// Скорость точек вдоль осей площадки при скоростях тел v: J v = (v_b − v_a) + (ω_b × r_b − ω_a × r_a).
inline Lanes3 relativePointVelocity(const ConePatch& p, const ConeSystem::Twist& a, const ConeSystem::Twist& b) {
    return toAxes(p, (wide(b.linear) - wide(a.linear)) +
                         (cross(wide(b.angular), p.armB) - cross(wide(a.angular), p.armA)));
}
inline Lanes3 relativePointVelocity(const ConePatch& p, const ConeSystem::Twist* v) {
    return relativePointVelocity(p, v[p.a], v[p.b]);
}

// Импульсы точек — телам: Jᵀ λ. Телу a достаётся минус то, что получает b.
inline void accumulateImpulses(const ConePatch& p, const Lanes3& impulse, ConeSystem::Twist* force) {
    const Lanes3 world = toWorld(p, impulse);
    const Lanes linear = sums(world);
    force[p.a].linear -= linear;
    force[p.a].angular -= sums(cross(p.armA, world));
    force[p.b].linear += linear;
    force[p.b].angular += sums(cross(p.armB, world));
}

// Скорость точек, у половин пары сил — от одного поворота, м/с. Разность сил пары уравновешена запертыми
// направлениями, и
// работа её на ходе середины сочленения — не работа пары.
inline Lanes3 workingVelocity(const ConePatch& p, const ConeSystem::Twist* v) {
    const Lanes3 whole = relativePointVelocity(p, v);
    if (!p.isLine) return whole;
    const Lanes turning = dot(p.axes[0], cross(wide(v[p.b].angular - v[p.a].angular), p.turningArm));
    return {pick(dot(p.turningArm, p.turningArm) > Lanes{}, turning, whole.x), whole.y, whole.z};
}

// Скорость, у которой до turn м/с в любую сторону прощено.
inline Lanes withoutTurn(Lanes speed, Lanes turn) { return speed - smaller(larger(speed, -turn), turn); }

// Скорость, с которой точка вправе сблизиться за подшаг: зазор сверх touchSeparation за время substep, м/с.
inline Lanes allowedApproachSpeed(const ConePatch& p, const ConePoints& c, Real substep) {
    return larger(p.separation - c.touchSeparation, Lanes{}) * (1 / substep);
}

// Слагаемое b скорости точек, от скоростей тел не зависящее: движение опоры, дуга поворота плеч и сближение.
inline Lanes3 biasVelocity(const ConePatch& p, const ConePoints& c, Real substep) {
    Lanes3 b = p.drivenVelocity + p.arcVelocity;
    b.x += allowedApproachSpeed(p, c, substep);
    if (p.isLine) b.x += p.springVelocity;
    return b;
}

// Закон Кулона для точки. Силы, которые он разрешает, зависят от того, стоит точка или скользит:
//   стоящей (coneFriction = μ > 0) — конус |λ_t| ≤ μ λ_n; равновесие на нём, если оно есть, находится (Моро);
//   скользящей (coneFriction = 0) — цилиндр λ_n ≥ 0, |λ_t| ≤ cylinderLimit: трение опоры не замечает,
//   и тело не всплывает.
// Точка сочленения (isLocked) держит любую силу.
//
// Ответ точки на y — ближайшая к y разрешённая сила: сама y, ноль или точка на поверхности. ConeRegions
// отмечает полосы, где ответ — сама y (inside) или ноль (open); у остальных он на поверхности.
struct ConeRegions {
    LaneMask inside, open;
};

inline ConeRegions regionsOf(const ConePoints& c, const Lanes3& y, const Lanes& friction) {
    const Lanes zero{};
    const Lanes tangent = tangentSquared(y);
    const Lanes limit = pick(c.coneFriction > zero, friction * y.x, c.cylinderLimit);
    const LaneMask inside = ((y.x > zero) & (tangent <= limit * limit)) | c.isLocked;
    // Ближайшая сила — ноль, если y в конусе, двойственном разрешённому: y_n ≤ 0 и μ |y_t| ≤ |y_n|.
    // У скользящей точки с ненулевым пределом трения такого конуса нет: касательную часть она оставляет.
    const LaneMask hasPolarCone = (c.coneFriction > zero) | (c.cylinderLimit <= zero);
    const LaneMask open = (y.x <= zero) & hasPolarCone &
                          (c.coneFriction * c.coneFriction * tangent <= y.x * y.x) & ~c.isLocked;
    return {inside, open};
}

// Ближайшая точка поверхности: её нормальная часть и доля, на которую умножается касательная часть y.
struct ConeSurfacePoint {
    Lanes normal, tangentScale;
};

// normalPart — нормальная часть y, tangentLength — длина её касательной части. Нормальная часть ближайшей
// точки — проекция пары (normalPart, tangentLength) на образующую (1, μ), не меньше нуля. Касательную часть y
// надо умножить на tangentScale: тогда её длина не больше предела трения.
inline ConeSurfacePoint projectOntoSurface(const ConePoints& c, Lanes normalPart, Lanes tangentLength,
                                           const Lanes& friction) {
    const Lanes zero{};
    const Lanes one = all(1);
    const Lanes normal = larger((normalPart + c.coneFriction * tangentLength) / (one + c.coneFriction * c.coneFriction),
                                zero);
    const Lanes frictionLimit = pick(c.coneFriction > zero, friction * normal, c.cylinderLimit);
    return {normal, smaller(frictionLimit / pick(tangentLength > zero, tangentLength, one), one)};
}

// Полоса вдоль прямой: импульс от lowest до highest, поперёк прямой силы нет. Упругой полосе достаётся доля
// 1 / (1 + m c) входа: тогда импульс и скорость связаны законом J v + b + c λ = 0.
inline Lanes takenByLine(const ConePoints& c) { return all(1) / (all(1) + c.lawMass * c.compliance); }
inline Lanes3 projectOntoLine(const ConePoints& c, const Lanes3& y) {
    return {smaller(larger(takenByLine(c) * y.x, c.lowest), c.highest), Lanes{}, Lanes{}};
}

// Границы полос на толчок в долю share подшага. Скорость конца кадра (тела не двигаются) предел хода меняет, только
// если он уже достигнут. speed — скорость вдоль полосы, м/с.
inline void setLineBounds(const ConePatch& patch, ConePoints& c, const Lanes& speed, Real share, bool bodiesMove) {
    const Lanes drag = patch.drag * speed;
    c.lowest = all(share) * (patch.lowest - drag);
    c.highest = all(share) * (patch.highest - drag);
    if (!bodiesMove) c.highest = pick(patch.lineGap > c.touchSeparation, Lanes{}, c.highest);
}

// Проекция y на разрешённые силы. Корень и деление нужны только тем, кто на поверхности.
inline Lanes3 projectOntoCoulomb(const ConePoints& c, const Lanes3& y, const Lanes& friction) {
    if (c.isLine) return projectOntoLine(c, y);
    const auto [inside, open] = regionsOf(c, y, friction);
    if (!any(~(inside | open))) return pick(inside, y, Lanes3{});
    const auto [normal, tangentScale] = projectOntoSurface(c, y.x, root(tangentSquared(y)), friction);
    return pick(inside, y, pick(open, Lanes3{}, Lanes3{normal, tangentScale * y.y, tangentScale * y.z}));
}

// Производная проекции там, где точка на поверхности. Конус: образующая g = (1, μ d), вдоль неё 1 / (1 + μ²).
// Цилиндр: g = (1, 0) при сближении; при расхождении тел (sideways) опоры нет, образующая — сам d, и
// производная вдоль неё есть, пока |y_t| не вышла за предел.
inline ConeProjectionDerivative surfaceDerivative(const ConePoints& c, const Lanes3& y, const Lanes& tangent,
                                                  const Lanes& tangentScale, LaneMask surface) {
    const Lanes zero{};
    const Lanes one = all(1);
    const Lanes inverse = one / pick(tangent > zero, tangent, one);
    const LaneMask sideways = (c.coneFriction <= zero) & (y.x <= zero);
    ConeProjectionDerivative derivative = {inverse * y.y,
                                           inverse * y.z,
                                           pick(sideways, zero, one),
                                           pick(sideways, one, c.coneFriction),
                                           Lanes{},
                                           pick(surface, tangentScale, zero)};
    derivative.alongWeight = pick(
        surface,
        pick(sideways, pick(tangent <= c.cylinderLimit, one, zero), one / (one + c.coneFriction * c.coneFriction)),
        zero);
    return derivative;
}

// Ответ закона на c.projectionInput: проекция — в projected. Заодно точка узнаёт, что она делает (state,
// insideCone), а у тех, кто на поверхности, — производную проекции (derivative).
inline void applyCoulombLaw(ConePoints& c, const Lanes& friction, Lanes3& projected) {
    const Lanes3& y = c.projectionInput;
    if (c.isLine) {
        const LaneMask isFree = (y.x > c.lowest) & (y.x < c.highest);
        projected = projectOntoLine(c, y);
        c.insideCone = Lanes{};
        c.state = ConePoints::State::Sliding;
        c.derivative = {all(1), Lanes{}, all(1), Lanes{}, pick(isFree, c.live, Lanes{}) * takenByLine(c), Lanes{}};
        return;
    }
    const auto [inside, open] = regionsOf(c, y, friction);
    const Lanes zero{};
    c.insideCone = pick(inside, all(1), zero);
    projected = pick(inside, y, Lanes3{});
    c.state = any(inside) ? ConePoints::State::Holding : ConePoints::State::Open;
    const LaneMask surface = ~(inside | open);
    if (!any(surface)) return;
    c.state = ConePoints::State::Sliding;
    const Lanes tangent = root(tangentSquared(y));
    const auto [normal, tangentScale] = projectOntoSurface(c, y.x, tangent, friction);
    c.derivative = surfaceDerivative(c, y, tangent, tangentScale, surface);
    projected = projected + pick(surface, Lanes3{normal, tangentScale * y.y, tangentScale * y.z}, Lanes3{});
}

// Насколько импульсы точек currentImpulse не отвечают закону, квадрат скорости, м²/с².
//
//   y = λ − takenShare (m u + ε (λ − λ₀)),   нарушение = |P_K(y) − λ|² / (takenShare m)²
//
// Слагаемое ε (λ − λ₀) — мягкость круга: жёсткость ρ не раздувает малую скорость до смены состояния точки.
// takenShare — доля массы точки m: единица, а при shared — massShare. Это доля, которая остаётся точке, если
// масса каждого тела поделена между всеми его точками (mass splitting, Tonge и др. 2012): вместе их
// ответы тело не перебрасывают.
inline Lanes lawViolationSquared(ConePoints& c, const Lanes& friction, Real softness, bool shared) {
    c.takenShare = shared ? c.massShare : all(1);
    c.projectionInput = c.currentImpulse - c.takenShare * (c.effectiveMass * c.axisVelocity +
                                                           all(softness) * (c.currentImpulse - c.startImpulse));
    if (c.isLine) c.lawMass = c.takenShare * c.effectiveMass;
    applyCoulombLaw(c, friction, c.projected);
    const Lanes3 wrong = c.projected - c.currentImpulse;
    const Lanes scale = shared ? c.inverseEffectiveMass / c.takenShare : c.inverseEffectiveMass;
    return dot(wrong, wrong) * scale * scale;
}

// Производная, когда импульсы идут своими переменными (ProximalRound::solvePrimalDual): собственное число q
// поперёк скольжения становится ε q / (1 − (1 − ε) q).
inline ConeProjectionDerivative softenedDerivative(const ConeProjectionDerivative& slope, Lanes softness) {
    return {slope.directionY,       slope.directionZ,
            slope.generatrixNormal, slope.generatrixTangent,
            slope.alongWeight,      softness * slope.acrossWeight / (1 - (1 - softness) * slope.acrossWeight)};
}

// То же для упругой полосы; у жёсткой доля остаётся единицей или нулём.
inline Lanes softenedLineWeight(const ConePoints& c, Real softness) {
    const Lanes taken = c.derivative.alongWeight;
    const Lanes share = softness * c.takenShare;
    return pick(c.compliance > Lanes{}, share * taken / (all(1) - (all(1) - share) * taken), taken);
}

// Образ вектора e под действием производной: along (g · e) g + across (h · e) h.
inline Lanes3 applyDerivative(const ConeProjectionDerivative& slope, const Lanes3& e) {
    const Lanes along = slope.alongWeight *
                        (slope.generatrixNormal * e.x +
                         slope.generatrixTangent * (slope.directionY * e.y + slope.directionZ * e.z));
    const Lanes across = slope.acrossWeight * (slope.directionY * e.z - slope.directionZ * e.y);
    const Lanes alongTangent = slope.generatrixTangent * along;
    return {slope.generatrixNormal * along, slope.directionY * alongTangent - slope.directionZ * across,
            slope.directionZ * alongTangent + slope.directionY * across};
}

} // namespace kp
