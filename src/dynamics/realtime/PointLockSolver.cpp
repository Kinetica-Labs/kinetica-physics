// Решение сочленений с запертой точкой в подшаге (PointLockSolver.hpp) — ядро Box3D (revolute_joint.c, weld_joint.c)
// как мягкая связь (b3Softness). Импульс подшага   λ = −massScale · mass · (Cdot + biasRate · C) − impulseScale ·
// λ_прежний, где C — расхождение точек сочленения на двух телах, Cdot — скорость расхождения, mass — эффективная
// масса точки. Запертые повороты решаются так же: у шарнира два, поперёк его оси, у жёсткого сочленения все три.

#include "PointLockSolver.hpp"
#include "joints/SingleFreedomJoint.hpp"
#include "dynamics/linkage/LinkageSearch.hpp"
#include "dynamics/linkage/LinkageStretch.hpp"
#include "body/PoseIntegration.hpp"

#include <cmath>

namespace kp {
namespace {

// Мягкость связи на подшаг, как b3Softness: доля ошибки, идущая в скорость, доля массы, доля прежнего импульса.
struct FloatSoftness {
    float biasRate, massScale, impulseScale;
};

Symmetric<float> sum(const Symmetric<float>& a, const Symmetric<float>& b) {
    return {a.xx + b.xx, a.xy + b.xy, a.xz + b.xz, a.yy + b.yy, a.yz + b.yz, a.zz + b.zz};
}

// Шарнир: заперты два поворота поперёк оси, они решаются вместе — матрицей 2 × 2 вдоль perpY и perpZ.
void solveAcross(PointLockRow& joint, BodyState& a, BodyState& b, FloatRotation frameA, FloatRotation turn,
                 FloatSoftness soft) {
    setHingeAxes(frameA, turn, joint);
    const float errorY = turn.vectorPart.y;
    const float errorZ = turn.vectorPart.z;
    const Symmetric<float> inverseInertia = sum(joint.inverseInertiaA, joint.inverseInertiaB);
    const Float3 responseY = inverseInertia.apply(joint.perpY);
    const Float3 responseZ = inverseInertia.apply(joint.perpZ);
    const float responseYY = joint.perpY.dot(responseY);
    const float responseZZ = joint.perpZ.dot(responseZ);
    const float responseYZ = joint.perpY.dot(responseZ);
    const float determinant = responseYY * responseZZ - responseYZ * responseYZ;
    if (std::abs(determinant) <= kSingularDeterminant) return;

    const Float3 spin = b.angularVelocity - a.angularVelocity;
    const float speedY = spin.dot(joint.perpY) + soft.biasRate * errorY;
    const float speedZ = spin.dot(joint.perpZ) + soft.biasRate * errorZ;
    const float inverseDeterminant = 1.0f / determinant;
    const float changeY = -soft.massScale * inverseDeterminant * (responseZZ * speedY - responseYZ * speedZ) -
                          soft.impulseScale * joint.angularImpulse.x;
    const float changeZ = -soft.massScale * inverseDeterminant * (responseYY * speedZ - responseYZ * speedY) -
                          soft.impulseScale * joint.angularImpulse.y;
    joint.angularImpulse.x += changeY;
    joint.angularImpulse.y += changeZ;
    const Float3 change = changeY * joint.perpY + changeZ * joint.perpZ;
    applyImpulse(a, b, joint, {}, change, change);
}

// Жёсткое сочленение: заперты все три поворота, решаются вместе матрицей угловой массы.
void solveAll(PointLockRow& joint, BodyState& a, BodyState& b, FloatRotation frameA, FloatRotation turn,
              FloatSoftness soft) {
    const Float3 error = -1.0f * frameA.rotate(turnBackToIdentity(turn));
    const Float3 change = -soft.massScale *
                              joint.angularMass.apply(b.angularVelocity - a.angularVelocity + soft.biasRate * error) -
                          soft.impulseScale * joint.angularImpulse;
    joint.angularImpulse = joint.angularImpulse + change;
    applyImpulse(a, b, joint, {}, change, change);
}

void solveTurns(PointLockRow& joint, BodyState& a, BodyState& b, FloatSoftness soft) {
    if (joint.turns == TurnLock::none) return;
    const FloatRotation frame = product(a.deltaRotation, joint.frameA);
    const FloatRotation turn = relativeTurn(frame, product(b.deltaRotation, joint.frameB));
    if (joint.turns == TurnLock::acrossAxis) solveAcross(joint, a, b, frame, turn, soft);
    if (joint.turns == TurnLock::all) solveAll(joint, a, b, frame, turn, soft);
}

// Совпадение точек мягкой связью.
void solvePoint(PointLockRow& joint, BodyState& a, BodyState& b, FloatSoftness soft) {
    const Float3 target = pointSpeed(joint, a, b) + soft.biasRate * pointError(joint, a, b);
    pushPoint(joint, a, b, -soft.massScale * joint.currentMass.apply(target) - soft.impulseScale * joint.linearImpulse);
}

// Чисел в памяти сочленения, решённого по прямым: линейный импульс, лишняя энергия и импульсы полос.
constexpr size_t kLineMemory = 4 + PointLockRow::kLaneSlots;

// Готовит сочленение по позам начала кадра: массы, оси, плечи и накопленные импульсы прошлого кадра.
PointLockRow prepareJoint(const Joint& source, size_t index, TurnLock turns, const std::vector<Body>& bodies,
                          const StepArray<BodySolverData>& data, const std::vector<Real>& memory) {
    const Body& bodyA = bodies[source.a];
    const Body& bodyB = bodies[source.b];
    PointLockRow joint;
    joint.a = source.a;
    joint.b = source.b;
    joint.index = index;
    joint.turns = turns;
    joint.isDynamicA = data[source.a].isDynamic;
    joint.isDynamicB = data[source.b].isDynamic;
    joint.inverseMassA = data[source.a].inverseMass;
    joint.inverseMassB = data[source.b].inverseMass;
    joint.inverseInertiaA = joint.startInertiaA = data[source.a].inverseInertia;
    joint.inverseInertiaB = joint.startInertiaB = data[source.b].inverseInertia;
    joint.angularMass = inverse(sum(joint.inverseInertiaA, joint.inverseInertiaB));

    joint.frameA = toFloat(bodyA.orientation * source.frameA);
    joint.frameB = toFloat(bodyB.orientation * source.frameB);
    joint.armA = toFloat(bodyA.orientation.rotate(source.anchorA));
    joint.armB = toFloat(bodyB.orientation.rotate(source.anchorB));
    joint.deltaCenter = toFloat(bodyB.position - bodyA.position);
    if (turns == TurnLock::acrossAxis) setHingeAxes(joint.frameA, relativeTurn(joint.frameA, joint.frameB), joint);

    if (memory.size() == 7) { // три числа линейного импульса, три углового и лишняя энергия (store)
        joint.linearImpulse = toFloat(Vector3{memory[0], memory[1], memory[2]});
        joint.angularImpulse = toFloat(Vector3{memory[3], memory[4], memory[5]});
        joint.gainedEnergy = float(memory[6]);
    }
    return joint;
}

} // namespace

PointLockSolver::PointLockSolver(const JointSet& joints, const std::vector<Body>& bodies,
                                 StepArray<BodySolverData>& data, const std::vector<std::vector<Real>>& memory,
                                 std::vector<size_t>& otherJoints, float h) {
    const std::vector<Real> noImpulses;
    for (size_t j = 0; j < joints.size(); ++j) {
        const auto lock = joints[j].pointLock();
        const int a = joints[j].a;
        const int b = joints[j].b;
        const bool areBothImmovable = data[a].inverseMass == 0 && data[b].inverseMass == 0;
        // Спящее сочленение не решается, и его импульсы остаются в памяти.
        if (areBothImmovable && !(bodies[a].hasInfiniteMass() && bodies[b].hasInfiniteMass())) continue;
        if (!lock || areBothImmovable) {
            otherJoints.push_back(j);
            continue;
        }
        const std::vector<Real>& impulses = j < memory.size() ? memory[j] : noImpulses;
        m_joints.push_back(prepareJoint(joints[j], j, *lock, bodies, data, impulses));
    }
    if (m_joints.empty()) {
        addLines(joints, otherJoints, bodies, data, memory);
        return;
    }
    m_rotatedInertia.resize(bodies.size());
    m_rotatedAt.assign(bodies.size(), -1);

    const StepArray<StepArray<int>> linkages = findLinkages(m_joints, joints, data);
    for (const StepArray<int>& members : linkages)
        for (const int member : members) {
            PointLockRow& joint = m_joints[member];
            joint.isInLinkage = true;
            // Предел скорости вращения отнимал бы у цепочки энергию и рвал сочленения: конец руки крутится быстро.
            data[joint.a].fastRotation = data[joint.b].fastRotation = true;
        }
    steadyOverstretched(linkages, m_joints, joints, bodies, data, h);
    for (PointLockRow& joint : m_joints) {
        joint.startInertiaA = data[joint.a].inverseInertia;
        joint.startInertiaB = data[joint.b].inverseInertia;
    }
    for (const StepArray<int>& members : linkages) m_linkages.emplace_back(members, m_joints, bodies, data, h);
    addLines(joints, otherJoints, bodies, data, memory);
}

namespace {

// Привязь или пружина в ползуне и шарнире; демпфер — тоже: он делит с ними запас устойчивости.
bool isSpringy(const Joint& joint) {
    const SingleFreedomJoint* freedom = joint.singleFreedom();
    return freedom ? freedom->stiffness > 0 || freedom->damping > 0 : joint.lineLock() == LineLock::pull;
}

} // namespace

// Строки ползунов и приводов — последними: номера прочих строк помнят цепочки.
void PointLockSolver::addLines(const JointSet& joints, const std::vector<size_t>& otherJoints,
                               const std::vector<Body>& bodies, const StepArray<BodySolverData>& data,
                               const std::vector<std::vector<Real>>& memory) {
    std::vector<int> springs(bodies.size(), 0);
    for (const size_t j : otherJoints)
        for (const int body : {joints[j].a, joints[j].b}) springs[body] += isSpringy(joints[j]);
    const auto springsAt = [&](int body) { return data[body].isDynamic ? springs[body] : 0; };

    for (const size_t j : otherJoints) {
        const Joint& source = joints[j];
        if (!isSolvedByLines(source) || (!data[source.a].isDynamic && !data[source.b].isDynamic)) continue;
        PointLockRow& row = m_joints.emplace_back(prepareJoint(source, j, TurnLock::all, bodies, data, {}));
        row.isLine = true;
        row.isPowered = source.pushes() || isSpringy(source) || source.lineLock() == LineLock::elastic;
        row.springsAtBody = std::max(springsAt(source.a), springsAt(source.b));
        if (j >= memory.size() || memory[j].size() != kLineMemory) continue;
        row.linearImpulse = toFloat(Vector3{memory[j][0], memory[j][1], memory[j][2]});
        row.gainedEnergy = float(memory[j][3]);
        for (int k = 0; k < PointLockRow::kLaneSlots; ++k) row.laneImpulses[k] = float(memory[j][4 + k]);
    }
}

void PointLockSolver::settleLines(std::vector<size_t>& otherJoints) {
    const auto isTaken = [&](size_t j) {
        return std::any_of(m_joints.rbegin(), m_joints.rend(), [&](const PointLockRow& row) {
            return row.isLine && row.index == j && row.coneIsland >= 0;
        });
    };
    if (m_joints.empty() || !m_joints.back().isLine) return;
    otherJoints.erase(std::remove_if(otherJoints.begin(), otherJoints.end(), isTaken), otherJoints.end());
    const auto isLeft = [](const PointLockRow& row) { return row.isLine && row.coneIsland < 0; };
    m_joints.erase(std::remove_if(m_joints.begin(), m_joints.end(), isLeft), m_joints.end());
}

void PointLockSolver::warmStart(StepArray<BodyState>& states) const {
    for (const PointLockRow& joint : m_joints) {
        if (joint.isInLinkage || joint.coneIsland >= 0) continue; // решаются прямо, начальное приближение им не нужно
        BodyState a = states[joint.a];
        BodyState b = states[joint.b];
        const Float3 armA = a.deltaRotation.rotate(joint.armA);
        const Float3 armB = b.deltaRotation.rotate(joint.armB);
        const Float3 turn = turnImpulse(joint);
        applyImpulse(a, b, joint, joint.linearImpulse, armA.cross(joint.linearImpulse) + turn,
                     armB.cross(joint.linearImpulse) + turn);
        storeVelocities(states, joint, a, b);
    }
}

void PointLockSolver::solve(StepArray<BodyState>& states, const SubstepSettings& step, bool useBias) {
    const Softness softness = useBias ? jointSoftness(step) : Softness::rigid();
    const FloatSoftness soft{float(softness.biasRate), float(softness.massScale), float(softness.impulseScale)};
    if (m_refresh) refreshPoses(states);
    for (Linkage& linkage : m_linkages) {
        if (useBias)
            linkage.push(m_joints, states, step.h);
        else
            linkage.stop(m_joints, states);
    }
    for (PointLockRow& joint : m_joints) {
        if (joint.isInLinkage || joint.coneIsland >= 0) continue;
        BodyState a = states[joint.a];
        BodyState b = states[joint.b];
        solveTurns(joint, a, b, soft);
        solvePoint(joint, a, b, soft);
        storeVelocities(states, joint, a, b);
    }
}

void PointLockSolver::refreshPoses(const StepArray<BodyState>& states) {
    ++m_poseCount;
    for (PointLockRow& joint : m_joints) {
        if (joint.coneIsland >= 0) continue; // его тела сейчас двигает другой поток
        const BodyState& a = states[joint.a];
        const BodyState& b = states[joint.b];
        refreshInertia(joint, a, b);
        if (!joint.isInLinkage) refreshPoint(joint, a, b);
    }
    for (Linkage& linkage : m_linkages) linkage.refresh(m_joints, states);
    m_refresh = false;
}

void PointLockSolver::store(std::vector<std::vector<Real>>& memory) const {
    for (const PointLockRow& joint : m_joints) {
        const Vector3 linear = toReal(joint.linearImpulse);
        if (joint.isLine) {
            std::vector<Real>& kept = memory[joint.index];
            kept = {linear.x, linear.y, linear.z, Real(joint.gainedEnergy)};
            kept.insert(kept.end(), std::begin(joint.laneImpulses), std::end(joint.laneImpulses));
            continue;
        }
        const Vector3 angular = toReal(joint.angularImpulse);
        const Real gained = joint.isInLinkage || joint.coneIsland >= 0 ? Real(joint.gainedEnergy) : 0;
        memory[joint.index] = {linear.x, linear.y, linear.z, angular.x, angular.y, angular.z, gained};
    }
}

// Тело a получает за подшаг −J и −(r_a × J + L) (applyImpulse); за кадр — substeps таких.
void PointLockSolver::writeReactions(const StepArray<BodyState>& states, std::vector<JointReaction>& reactions,
                                     int substeps) const {
    for (const PointLockRow& joint : m_joints) {
        const Float3 armA = states[joint.a].deltaRotation.rotate(joint.armA);
        JointReaction& reaction = reactions[joint.index];
        reaction.known = true;
        reaction.impulse = -Real(substeps) * toReal(joint.linearImpulse);
        reaction.freedomImpulse = Real(substeps) * Real(joint.freedomImpulse);
        reaction.angularImpulse = -Real(substeps) * toReal(armA.cross(joint.linearImpulse) + turnImpulse(joint));
    }
}

const Symmetric<float>& PointLockSolver::inertiaInPose(int body, const Symmetric<float>& start, Rotation<float> turn) {
    if (m_rotatedAt[body] != m_poseCount) {
        m_rotatedInertia[body] = rotatedInertia(start, turn);
        m_rotatedAt[body] = m_poseCount;
    }
    return m_rotatedInertia[body];
}

void PointLockSolver::refreshInertia(PointLockRow& joint, const BodyState& a, const BodyState& b) {
    if (joint.isDynamicA) joint.inverseInertiaA = inertiaInPose(joint.a, joint.startInertiaA, a.deltaRotation);
    if (joint.isDynamicB) joint.inverseInertiaB = inertiaInPose(joint.b, joint.startInertiaB, b.deltaRotation);
    if (joint.turns == TurnLock::all) joint.angularMass = inverse(sum(joint.inverseInertiaA, joint.inverseInertiaB));
}

} // namespace kp
