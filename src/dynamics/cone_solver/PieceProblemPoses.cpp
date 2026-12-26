// Точки вслед за телами: зазоры, плечи и инерция по позам, а не по скоростям.
//
// Решатель двигает точки скоростями тел, то есть в первом порядке по времени, а тела тем временем
// поворачиваются. Поворот меняет зазоры и плечи ещё и во втором порядке, и сложенные скорости этого не видят.
// Поэтому, когда самая быстрая точка прошла заметную долю плеча (kArmDrift), зазоры пересчитываются по позам
// тел. Плечо, ушедшее дальше той же доли, ставится заново, и инерция тела поворачивается с ним.

#include "PieceProblem.hpp"

#include "ConeMath.hpp"
#include "math/FloatLanes.hpp"
#include "math/ForceInline.hpp"

#include <limits>

namespace kp {
namespace {

// Доля наименьшего из наибольших плеч тел (m_smallestArm): на столько точки уходят между сверками по позам.
constexpr Real kArmDrift = Real(1e-4);

// На сколько плечи ушли с поворотом тела от начала кадра: R r − r = 2 (w t + v × t), t = v × r,
// где (w, v) — кватернион поворота.
Lanes3 armTurnOf(const BodyState& state, const Lanes3& arm) {
    const Lanes3 v = wide(packed(toReal(state.deltaRotation.vectorPart)));
    const Lanes3 t = cross(v, arm);
    return all(2) * (all(state.deltaRotation.scalarPart) * t + cross(v, t));
}

// to = R from Rᵀ, где колонки R — axes.
KP_FORCE_INLINE void rotateMatrix(const Lanes (&axes)[3], const Lanes (&from)[3], Lanes (&to)[3]) {
    const Lanes across[3] = {combineRows(axes, from[0]), combineRows(axes, from[1]), combineRows(axes, from[2])};
    for (int k = 0; k < 3; ++k)
        to[k] = all(axes[0][k]) * across[0] + all(axes[1][k]) * across[1] + all(axes[2][k]) * across[2];
}

} // namespace

// Прошли ли точки с последней сверки, считая половину пути следующего подшага, больше kArmDrift плеча.
// Сочленения сверяются всегда: их расхождение поправляет ближайший же толчок.
bool PieceProblem::hasDrifted() const {
    return hasJoints() ||
           m_travelSinceRefresh + m_solver.maxPointTravel() / 2 > kArmDrift * m_smallestArm;
}

void PieceProblem::finishSubstep() {
    m_supports.advance(m_frame.h);
    addTravel(m_solver.maxPointTravel());
}

// Движущиеся опоры могли повернуться: с ними сверка — перед ближайшим же толчком.
void PieceProblem::restartDriftCount() {
    m_travelSinceRefresh = m_supports.empty() ? Real(0) : std::numeric_limits<Real>::infinity();
}

// Если плечи переставлены, вместе с ними поворачивается и инерция.
void PieceProblem::refreshFromPoses() {
    restartDriftCount();
    bool armsReset = false;
    ConePatch* const patches = m_solver.patches().data();
    for (size_t i = 0; i < m_origins.size(); ++i) {
        const PatchOrigin& origin = m_origins[i];
        if (origin.line >= 0) {
            refreshLines(origin, patches[i]);
            armsReset = true;
            continue;
        }
        armsReset |= origin.joint < 0 ? refreshPatch(origin, patches[i]) : refreshJoint(origin, patches[i]);
    }
    if (armsReset) rotateInertia();
    m_solver.patchesRefreshed(armsReset);
}

// Зазоры и плечи площадки — по позам её тел. Ответ — переставлены ли плечи.
KP_FORCE_INLINE bool PieceProblem::refreshPatch(const PatchOrigin& origin, ConePatch& patch) {
    const BodyState& stateA = stateOf(origin.a, origin.supports.a);
    const BodyState& stateB = stateOf(origin.b, origin.supports.b);
    const Lanes3 turnA = patch.pinnedA * armTurnOf(stateA, origin.armA);
    const Lanes3 turnB = patch.pinnedB * armTurnOf(stateB, origin.armB);

    // Сдвиг тела B относительно A у точки: вдоль нормали он меняет зазор, поперёк — скользит.
    const Lanes3& normal = patch.axes[0];
    const Lanes3 relativeShift = origin.live *
                                 (wide(packed(toReal(stateB.deltaPosition - stateA.deltaPosition))) + (turnB - turnA) -
                                  origin.shiftAtSearch);
    const Lanes separationChange = dot(normal, relativeShift);
    const Lanes3 tangentShift = relativeShift - separationChange * normal;
    patch.separation = origin.separation + separationChange;

    // Точка поворачивается с телами. Скольжение пары делится между ними по slideShareB, а круглое тело держит
    // точку под своим центром. Точка общая у обоих тел и стоит посередине зазора: зазор закрылся — она на обеих
    // поверхностях, и трение пары моментов не создаёт.
    const Lanes3 closedHalf = (Real(0.5) * separationChange) * normal;
    const Lanes3 armA = origin.armA + turnA + (1 - origin.slideShareB) * tangentShift + closedHalf;
    const Lanes3 armB = origin.armB + turnB - origin.slideShareB * tangentShift - closedHalf;

    // После build тело без массы значится в площадке под номером bodyCount(), за последним телом куска: его
    // плечо не считается.
    const Lanes3 movedA = armA - patch.armA;
    const Lanes3 movedB = armB - patch.armB;
    const Lanes movedSquared = kp::larger(all(size_t(patch.a) < bodyCount()) * dot(movedA, movedA),
                                          all(size_t(patch.b) < bodyCount()) * dot(movedB, movedB));
    const Real limitSquared = kArmDrift * kArmDrift * m_smallestArm * m_smallestArm;
    const bool isArmsReset = largest(origin.live * movedSquared) > limitSquared;
    if (isArmsReset) {
        patch.armA = armA;
        patch.armB = armB;
    }
    if (origin.supports.any()) m_supports.movePoints(origin.supports, origin.live, armA, armB, patch);
    return isArmsReset;
}

// Плечи сочленения и расхождение его точек — по позам тел. Ответ — сдвинулись ли плечи.
bool PieceProblem::refreshJoint(const PatchOrigin& origin, ConePatch& patch) {
    const BodyState& stateA = stateOf(origin.a, origin.supports.a);
    const BodyState& stateB = stateOf(origin.b, origin.supports.b);
    const Lanes3 turnA = armTurnOf(stateA, origin.armA);
    const Lanes3 turnB = armTurnOf(stateB, origin.armB);
    const Lanes3 armA = origin.armA + turnA;
    const Lanes3 armB = origin.armB + turnB;
    const Lanes3 movedA = armA - patch.armA;
    const Lanes3 movedB = armB - patch.armB;
    constexpr Real kSamePlace = Real(1e-7); // доля плеча: меньший сдвиг — округление поз
    const Real limitSquared = kSamePlace * kSamePlace * m_smallestArm * m_smallestArm;

    patch.separation = Lanes{};
    patch.jointGap = origin.gap + origin.live * (wide(packed(toReal(stateB.deltaPosition - stateA.deltaPosition))) +
                                                 (turnB - turnA));
    if (origin.supports.any()) m_supports.movePoints(origin.supports, origin.live, armA, armB, patch);
    if (!(largest(kp::larger(dot(movedA, movedA), dot(movedB, movedB))) > limitSquared)) return false;
    patch.armA = armA;
    patch.armB = armB;
    return true;
}

// Прямые, точки на них и скорость, которую держит привод.
void PieceProblem::refreshLines(const PatchOrigin& origin, ConePatch& patch) {
    const LineJoint& joint = m_lines[size_t(origin.line)];
    placeLines(joint, origin.firstLane, {stateOf(origin.a, origin.supports.a), stateOf(origin.b, origin.supports.b)},
               patch);
    patch.drivenVelocity = Lanes3{};
    if (origin.supports.any()) m_supports.movePoints(origin.supports, origin.live, patch.armA, patch.armB, patch);
    for (int k = 0; k < patch.pointCount; ++k)
        patch.drivenVelocity.x[k] -= joint.lanes[origin.firstLane + k].speed;
}

// Инерция поворачивается с телом, R I Rᵀ: иначе импульс посреди кадра меняет момент тела не на r × λ.
void PieceProblem::rotateInertia() {
    for (size_t i = 0; i < bodyCount(); ++i) {
        const auto& rotation = m_frame.states[bodyAt(i)].deltaRotation;
        const Quaternion turn{rotation.scalarPart, rotation.vectorPart.x, rotation.vectorPart.y, rotation.vectorPart.z};
        const Lanes axes[3] = {packed(turn.rotate({1, 0, 0})), packed(turn.rotate({0, 1, 0})),
                               packed(turn.rotate({0, 0, 1}))};
        ConeBody& body = m_solver.bodies()[i];
        rotateMatrix(axes, m_startInertia[i].own, body.inertia);
        rotateMatrix(axes, m_startInertia[i].inverse, body.inverseInertia);
    }
}

} // namespace kp
