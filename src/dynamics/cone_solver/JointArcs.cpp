#include "JointArcs.hpp"
#include "ConeMath.hpp"

#include <algorithm>
#include <utility>

namespace kp {
namespace {

using Twist = ConeSystem::Twist;

// На сколько поворот тела за подшаг h уводит конец плеча от касательной, м/с: (R r − r) / h − ω × r. Поворот — как у
// movePose: R r − r = 2 (t × r + t × (t × r)) / (1 + |t|²), t = ½ h ω.
//
// Решатель берёт дугу по прошлому ответу и решает снова. Пока тело поворачивается за подшаг меньше чем на радиан,
// ответы сходятся. Дальше дуга растёт так же быстро, как сама скорость, и каждый ответ был бы больше прошлого. Поэтому
// тело, которое крутится быстрее, получает дугу одного радиана.
Lanes3 arcOf(const Twist& velocity, const Lanes3& arm, Real h) {
    constexpr Real kMostHalfTurn = Real(0.5); // рад
    Lanes halfTurn = (h / 2) * velocity.angular;
    const Real squared = sum(halfTurn * halfTurn);
    if (squared > kMostHalfTurn * kMostHalfTurn) halfTurn *= kMostHalfTurn / sqrt(squared);
    const Lanes3 t = wide(halfTurn);
    const Lanes3 across = cross(t, arm);
    const Lanes3 chord = all(2 / (1 + sum(halfTurn * halfTurn))) * (across + cross(t, across));
    return all(1 / h) * (chord - all(2) * across);
}

// Средняя за подшаг h скорость конца плеча arm, м/с: за подшаг он сдвинется ровно на h · armVelocity.
Lanes3 armVelocity(const Twist& velocity, const Lanes3& arm, Real h) {
    return arcOf(velocity, arm, h) + cross(wide(velocity.angular), arm);
}

// То же, что arcOf, если плечо arm уже отодвинуто от начала подшага на shift.
Lanes3 arcOf(const Twist& velocity, const Lanes3& arm, const Lanes3& shift, Real h) {
    return arcOf(velocity, arm - shift, h) - cross(wide(velocity.angular), shift);
}

// Скорость, которая вместе с J v сводит точки сочленения к концу подшага, м/с. Опора без массы ходит сама по себе:
// её дуга — в centripetal.
Lanes3 jointArcVelocity(const ConeSystem& system, size_t patchIndex) {
    const ConePatch& patch = system.patches[patchIndex];
    const Real h = system.substep;
    const Lanes3 arcs = arcOf(system.velocity[patch.b], patch.armB, patch.armShiftB, h) -
                        arcOf(system.velocity[patch.a], patch.armA, patch.armShiftA, h);
    return system.points[patchIndex].live *
           (all(1 / h) * patch.jointGap + toAxes(patch, arcs) + all(h / 2) * patch.centripetal);
}

// Пара сил отвечает только за поворот, а середину сочленения за подшаг ведут по дуге запертые направления. Дуга здесь
// та же, что у них: иначе половины пары требовали бы разного и давили бы друг против друга до предела силы.
Lanes middleArcVelocity(const ConeSystem& system, const ConePatch& patch) {
    const Real h = system.substep;
    const Lanes3 arcs = arcOf(system.velocity[patch.b], patch.armB - patch.turningArm, h) -
                        arcOf(system.velocity[patch.a], patch.rail - patch.turningArm, h) +
                        all(h / 2) * patch.centripetal;
    return pick(dot(patch.turningArm, patch.turningArm) > Lanes{}, dot(patch.axes[0], arcs), Lanes{});
}

} // namespace

// Предел наклона: за подшаг угол между осями тел меняется не на h n · (ω_b − ω_a), потому что и n поворачивается. Ось,
// идущая вдоль края конуса, по касательной выходила бы за него. Ответ — разница этих изменений на плече пары, м/с.
Lanes tiltArcVelocity(const ConeSystem& system, const ConePatch& patch) {
    const Lanes3& axisA = patch.tiltAxisA;
    const Lanes3& axisB = patch.tiltAxisB;
    const LaneMask isTilt = dot(axisA, axisA) > Lanes{};
    if (!any(isTilt)) return Lanes{};

    const Real h = system.substep;
    const Twist& a = system.velocity[patch.a];
    const Twist& b = system.velocity[patch.b];
    const Lanes3 turning = wide(b.angular - a.angular);
    const Lanes arm = root(dot(patch.turningArm, patch.turningArm));
    // До края, который за подшаг не достать, поправка не нужна, а у самой оси конуса она скачет.
    const LaneMask isNear = patch.lineGap < all(2 * h) * arm * root(dot(turning, turning));
    if (!any(isTilt & isNear)) return Lanes{};

    const auto turned = [&](const Twist& velocity, const Lanes3& axis) {
        return axis + all(h) * armVelocity(velocity, axis, h);
    };
    const auto sineOf = [](const Lanes3& x, const Lanes3& y) {
        const Lanes3 across = cross(x, y);
        return root(dot(across, across));
    };
    const Lanes3 nextA = turned(a, axisA);
    const Lanes3 nextB = turned(b, axisB);
    const Lanes sine = sineOf(nextA, nextB) * dot(axisA, axisB) - dot(nextA, nextB) * sineOf(axisA, axisB);
    const Lanes change = sine + (sine * sine * sine) / all(6); // арксинус малого угла
    const Lanes tangent = dot(patch.axes[0], cross(turning, patch.turningArm));
    return pick(isTilt & isNear, -(1 / h) * arm * change - tangent, Lanes{});
}

namespace {

// То же для полос вдоль прямых. Точка тела b сходит с прямой тела a на n · w, где w — от точки прямой к ней; к концу
// подшага повернутся и плечи, и сама прямая n. Тяга удлиняется на |w| − rodLength. До предела хода остаётся lineGap.
Lanes lineArcVelocity(const ConeSystem& system, size_t patchIndex) {
    const ConePatch& patch = system.patches[patchIndex];
    const Real h = system.substep;
    const Twist& a = system.velocity[patch.a];
    const Twist& b = system.velocity[patch.b];
    const auto shiftOf = [&](const Twist& velocity, const Lanes3& arm) {
        return all(h) * armVelocity(velocity, arm, h);
    };
    const Lanes3 normal = patch.axes[0] + shiftOf(a, patch.axes[0]);
    const Lanes3 offset = (patch.armA - patch.rail) + all(h) * (wide(b.linear) - wide(a.linear)) +
                          (shiftOf(b, patch.armB) - shiftOf(a, patch.rail));
    // Расхождение не больше touchSeparation не исправляется: предмет, зажатый двумя пальцами, связан с избытком, и
    // точные требования рельсов и касаний спорили бы друг с другом, наращивая внутренние силы до срыва.
    const Lanes& slack = system.points[patchIndex].touchSeparation;
    const Lanes error = dot(patch.axes[0], patch.armA - patch.rail) - patch.rodLength;
    const Lanes excused = smaller(larger(error, -slack), slack);
    const Lanes passed = dot(patch.along, offset);
    const Lanes nextError = pick(patch.rodLength > Lanes{}, root(dot(offset, offset)) - patch.rodLength,
                                 dot(normal, offset) - Real(0.5) * patch.bend * passed * passed);
    const Lanes placed = (1 / h) * (nextError - excused) - relativePointVelocity(patch, system.velocity.data()).x +
                         (h / 2) * patch.centripetal.x;
    const Lanes free = (1 / h) * patch.lineGap + middleArcVelocity(system, patch) + tiltArcVelocity(system, patch);
    return system.points[patchIndex].live * pick(patch.isPlaced > Lanes{}, placed, free);
}

struct StiffnessRows {
    Lanes rows[3]{};
};

// Импульс push тянет конец плеча end наружу: жёсткость поперёк плеча (end · push) (1 − e eᵀ), e = end / |end|.
void addTension(const Lanes3& end, const Lanes3& push, StiffnessRows& to) {
    const Lanes squared = dot(end, end);
    const Lanes pull = pick(squared > Lanes{}, larger(dot(end, push), Lanes{}) / squared, Lanes{});
    const Real whole = sum(pull * squared);
    const Lanes3 pulled = pull * end;
    to.rows[0] += Lanes{whole, 0, 0, 0} - sums(pulled.x * end);
    to.rows[1] += Lanes{0, whole, 0, 0} - sums(pulled.y * end);
    to.rows[2] += Lanes{0, 0, whole, 0} - sums(pulled.z * end);
}

void invertSymmetric(const Lanes (&m)[3], Lanes (&inverse)[3]) {
    const Real xx = m[1][1] * m[2][2] - m[1][2] * m[1][2];
    const Real xy = m[0][2] * m[1][2] - m[0][1] * m[2][2];
    const Real xz = m[0][1] * m[1][2] - m[0][2] * m[1][1];
    const Real yy = m[0][0] * m[2][2] - m[0][2] * m[0][2];
    const Real yz = m[0][1] * m[0][2] - m[0][0] * m[1][2];
    const Real zz = m[0][0] * m[1][1] - m[0][1] * m[0][1];
    const Real scale = 1 / (m[0][0] * xx + m[0][1] * xy + m[0][2] * xz);
    inverse[0] = scale * Lanes{xx, xy, xz, 0};
    inverse[1] = scale * Lanes{xy, yy, yz, 0};
    inverse[2] = scale * Lanes{xz, yz, zz, 0};
}

// Меняет сдвиг плеч запертых точек: shiftOf(скорость тела, плечо начала подшага), м.
template<class ShiftOf> void shiftArms(ConeSystem& system, const ShiftOf& shiftOf) {
    const auto place = [&](int body, Lanes3& arm, Lanes3& shift) {
        const Lanes3 start = arm - shift;
        shift = shiftOf(system.velocity[body], start);
        arm = start + shift;
    };
    for (ConePatch& patch : system.patches) {
        if (!patch.isJoint || patch.isLine) continue;
        place(patch.a, patch.armA, patch.armShiftA);
        place(patch.b, patch.armB, patch.armShiftB);
    }
}

} // namespace

Lanes3 arcVelocityOf(const ConeSystem& system, size_t patchIndex) {
    if (system.patches[patchIndex].isLine) return {lineArcVelocity(system, patchIndex), Lanes{}, Lanes{}};
    return jointArcVelocity(system, patchIndex);
}

void ArcSearch::restart() {
    m_solves = 0;
    m_share = 1;
    m_hasNext = false;
}

Lanes3 ArcSearch::next(const ConeSystem& system, size_t patchIndex) const {
    return m_hasNext ? m_next[patchIndex] : arcVelocityOf(system, patchIndex);
}

Real ArcSearch::measureError(const ConeSystem& system) {
    std::swap(m_error, m_lastError);
    m_error.assign(system.patches.size(), Lanes3{});
    Lanes worst{};
    for (size_t i = 0; i < system.patches.size(); ++i) {
        if (!system.patches[i].isJoint) continue;
        m_error[i] = arcVelocityOf(system, i) - system.patches[i].arcVelocity;
        worst = larger(worst, dot(m_error[i], m_error[i]));
    }
    return sqrt(largest(worst));
}

void ArcSearch::improve(const ConeSystem& system) {
    constexpr Real kMostShare = 4; // |θ|: дальше прямая по двум точкам не заслуживает веры
    if (++m_solves < 2) return;
    Real along = 0, squared = 0;
    for (size_t i = 0; i < m_error.size(); ++i) {
        const Lanes3 change = m_error[i] - m_lastError[i];
        along += sum(dot(m_lastError[i], change));
        squared += sum(dot(change, change));
    }
    if (squared > 0) m_share *= -along / squared;
    m_share = std::max(-kMostShare, std::min(kMostShare, m_share));
    m_next.resize(system.patches.size());
    for (size_t i = 0; i < m_next.size(); ++i)
        m_next[i] = system.patches[i].arcVelocity + all(m_share) * m_error[i];
    m_hasNext = true;
}

void moveArmsToMiddle(ConeSystem& system) {
    const Real h = system.substep;
    shiftArms(system, [&](const Twist& velocity, const Lanes3& arm) {
        return all(h / 2) * armVelocity(velocity, arm, h);
    });
}

void stiffenByTension(ConeSystem& system, Real share, StepArray<Twist>& start) {
    const Real halfPush = share * system.substep / 2;
    StepArray<StiffnessRows> stiffness(system.velocity.size());
    for (auto [patch, points] : system.eachPatch()) {
        if (!patch.isJoint || patch.isLine) continue;
        const Lanes3 push = (halfPush * points.live) * toWorld(patch, patch.impulse);
        addTension(patch.armB + patch.armShiftB, push, stiffness[size_t(patch.b)]);
        addTension(patch.armA + patch.armShiftA, -push, stiffness[size_t(patch.a)]);
    }
    for (size_t b = 0; b < system.bodies.size(); ++b) {
        ConeBody& body = system.bodies[b];
        const Lanes damp = dampingOverShare(body.damp.angular, share);
        const Lanes free = damp * start[b].angular + share * body.gain.angular;
        const Lanes& spin = system.velocity[b].angular;
        const Lanes moment = combineRows(body.inertia, free) + combineRows(stiffness[b].rows, spin);
        for (int k = 0; k < 3; ++k) body.inertia[k] += stiffness[b].rows[k];
        invertSymmetric(body.inertia, body.inverseInertia);
        start[b].angular = (combineRows(body.inverseInertia, moment) - share * body.gain.angular) / damp;
    }
}

void returnArmsToStart(ConeSystem& system) {
    shiftArms(system, [](const Twist&, const Lanes3&) { return Lanes3{}; });
}

} // namespace kp
