// Задача куска из касаний кадра и импульсы обратно в касания: нормальные — по точкам, трение — силой и моментом
// вокруг нормали.

#include "PieceProblem.h"

#include "ConeMath.h"
#include "FrictionSpread.h"
#include "dynamics/linkage/LinkageStretch.h"
#include "math/FloatLanes.h"
#include "math/ForceInline.h"
#include "math/Tolerances.h"

#include <algorithm>
#include <limits>

namespace kp {
namespace {

constexpr int kPointsPerPatch = 4;
constexpr Real kFullWeightGap = Real(0.02); // м: у точки с меньшим зазором вес единица, на удвоенном — ноль
constexpr Real kLeverShare = Real(1e-6);    // доля разброса всех точек, ниже которой у нагруженных нет плеча

// Касание в осях решателя: его точки и импульсы, которые оно держало в конце прошлого кадра.
struct ContactSnapshot {
    Vector3 axes[3]; // нормаль и две касательные
    Lanes3 armA, armB;
    Lanes3 impulse; // Н·с: x — нормальный, y и z — трение вдоль касательных
    Lanes separation{}, live{};
    Lanes y{}, z{};                // координаты точек вдоль касательных, от центра тела A
    Real middleY = 0, middleZ = 0; // центр касания вдоль касательных
};

template<class Vec> void setLane(Lanes3& to, int lane, const Vec& from) {
    to.x[lane] = from.x;
    to.y[lane] = from.y;
    to.z[lane] = from.z;
}

void copyLane(const Lanes3& from, int fromLane, Lanes3& to, int toLane) {
    to.x[toLane] = from.x[fromLane];
    to.y[toLane] = from.y[fromLane];
    to.z[toLane] = from.z[fromLane];
}

// Координата каждой точки вдоль оси.
Lanes coordinateAlong(Vector3 axis, const Lanes3& points) {
    return axis.x * points.x + axis.y * points.y + axis.z * points.z;
}

// Трение касания с прошлого кадра — его точкам, не выше предела каждой (spreadFriction). У одной нагруженной
// точки плеча нет, и момент ей не передать.
void warmStartFriction(const Contact& contact, ContactSnapshot& snapshot) {
    const Real totalNormal = sum(snapshot.impulse.x);
    if (!(totalNormal > 0)) return;

    const Vector3 tangent = toReal(contact.impulse.tangent);
    const FrictionImpulse target{tangent.dot(snapshot.axes[1]), tangent.dot(snapshot.axes[2]), contact.impulse.twist};
    const Lanes share = snapshot.impulse.x * (1 / totalNormal);
    const Real centerY = sum(share * snapshot.y);
    const Real centerZ = sum(share * snapshot.z);
    const Lanes fromCenterY = snapshot.y - centerY;
    const Lanes fromCenterZ = snapshot.z - centerZ;
    const Lanes reachSquared = fromCenterY * fromCenterY + fromCenterZ * fromCenterZ;

    // Момент касания считан вокруг его центра, а точки раскладывают его вокруг центра нормальных импульсов:
    // переносим на разность d центров, M' = M − d × F.
    const Real twist = target.twist -
                       ((centerY - snapshot.middleY) * target.z - (centerZ - snapshot.middleZ) * target.y);
    const bool hasLeverArms = sum(share * reachSquared) > kLeverShare * sum(snapshot.live * reachSquared);
    const FrictionReply reply = spreadFriction(
        {share, fromCenterY, fromCenterZ, contact.friction * totalNormal, hasLeverArms}, {target.y, target.z, twist});
    snapshot.impulse.y = reply.y;
    snapshot.impulse.z = reply.z;
}

ContactSnapshot snapshotOf(const Contact& contact) {
    ContactSnapshot snapshot;

    // Оси заново в Real: перекос осей float (1e-7), умноженный на жёсткость 1/ε, вырастал до тысячных долей
    // веса, и импульс терялся.
    const Vector3 given = toReal(contact.normal);
    const Vector3 normal = (1 / given.length()) * given;
    const Vector3 firstTangent = tangentOf(normal);
    snapshot.axes[0] = normal;
    snapshot.axes[1] = firstTangent.cross(normal);
    snapshot.axes[2] = firstTangent;

    for (int k = 0; k < contact.pointCount; ++k) {
        const PointInput<float>& point = contact.points[k];
        setLane(snapshot.armA, k, point.armA);
        setLane(snapshot.armB, k, point.armB);
        snapshot.separation[k] = point.separation;
        snapshot.live[k] = 1;
        snapshot.impulse.x[k] = contact.impulse.normal[k];
    }

    // Центр касания — по весам точек, как у проходов (prepareMasses).
    const Lanes weight = snapshot.live *
                         kp::smaller(all(1), kp::larger(all(kLeastWeight), 2 - snapshot.separation / kFullWeightGap));
    snapshot.y = coordinateAlong(snapshot.axes[1], snapshot.armA);
    snapshot.z = coordinateAlong(snapshot.axes[2], snapshot.armA);
    snapshot.middleY = sum(weight * snapshot.y) / sum(weight);
    snapshot.middleZ = sum(weight * snapshot.z) / sum(weight);

    warmStartFriction(contact, snapshot);
    return snapshot;
}

void setRows(Lanes (&rows)[3], const Symmetric<float>& matrix) {
    rows[0] = Lanes{matrix.xx, matrix.xy, matrix.xz, 0};
    rows[1] = Lanes{matrix.xy, matrix.yy, matrix.yz, 0};
    rows[2] = Lanes{matrix.xz, matrix.yz, matrix.zz, 0};
}

Matrix3x3 matrixOf(const Symmetric<float>& symmetric) {
    return Matrix3x3{{{symmetric.xx, symmetric.xy, symmetric.xz},
                      {symmetric.xy, symmetric.yy, symmetric.yz},
                      {symmetric.xz, symmetric.yz, symmetric.zz}}};
}

ConeBody coneBodyOf(const BodySolverData& data, const BodyState& state) {
    ConeBody body;
    body.mass = 1 / Real(data.inverseMass);
    setRows(body.inverseInertia, data.inverseInertia);
    const Matrix3x3 inertia = matrixOf(data.inverseInertia).inverse();
    for (int k = 0; k < 3; ++k) body.inertia[k] = packed(inertia.rows[k]);
    body.velocity = {packed(toReal(state.linearVelocity)), packed(toReal(state.angularVelocity))};
    body.gain = {packed(toReal(data.linearGain)), packed(toReal(data.angularGain))};
    body.damp = {all(data.linearDampingFactor), all(data.angularDampingFactor)};
    return body;
}

// Точка k снимка — на полосу lane площадки.
void putPointInPatch(const ContactSnapshot& from, int k, const Contact& contact, bool isFresh, ConePatch& patch,
                     int lane) {
    for (int axis = 0; axis < 3; ++axis) setLane(patch.axes[axis], lane, from.axes[axis]);
    copyLane(from.armA, k, patch.armA, lane);
    copyLane(from.armB, k, patch.armB, lane);
    copyLane(from.impulse, k, patch.impulse, lane);
    patch.separation[lane] = from.separation[k];
    patch.friction[lane] = contact.friction;
    patch.fresh[lane] = isFresh;
    patch.pinnedA[lane] = contact.pinnedA;
    patch.pinnedB[lane] = contact.pinnedB;
}

} // namespace

void PieceProblem::build(const Piece& piece) {
    m_piece = piece;
    m_travelSinceSearch = 0;
    m_solver.clear();
    m_startInertia.clear();
    m_origins.clear();
    m_lines.clear();
    m_supports.clear();
    m_hasGyroscopicTorque = false;
    m_hasOutsidePoints = m_island.hasBridges();

    const size_t patchCount = m_piece.edgeEnd - m_piece.edgeBegin + m_piece.jointEnd - m_piece.jointBegin;
    m_isLooped = hasLoops();
    m_origins.reserve(patchCount);
    m_solver.patches().reserve(patchCount);
    for (size_t i = 0; i < bodyCount(); ++i) addBody(bodyAt(i));
    m_linkedBodies.clear();
    for (size_t i = 0; hasJoints() && i < bodyCount(); ++i) m_linkedBodies.push_back(m_frame.list.bodyData[bodyAt(i)]);
    for (size_t i = m_piece.jointBegin; i < m_piece.jointEnd; ++i) addJoint(m_island.joints[i]);
    for (size_t i = m_piece.edgeBegin; i < m_piece.edgeEnd; ++i) {
        const IslandEdge& link = m_island.edges[i];
        if (link.includedPoints) addPoints(int(i), link.includedPoints, !m_frame.list.edges[link.contact].hadImpulse);
        m_hasOutsidePoints |= link.excludedPoints() != 0;
    }

    if (m_hasOutsidePoints) clearDisplacements();
    if (m_frame.substepRatio > 1) lengthenSubstep();
    assemble();
    restartDriftCount();
}

// У дерева связей не больше, чем тел. Привязь не в счёт: её сила известна по растяжению и ничего не запирает.
bool PieceProblem::hasLoops() const {
    size_t locks = m_piece.edgeEnd - m_piece.edgeBegin;
    for (size_t i = m_piece.jointBegin; i < m_piece.jointEnd; ++i) {
        const PointLockRow& row = (*m_frame.jointRows)[m_island.joints[i].row];
        locks += (*m_frame.joints)[row.index].lineLock() != LineLock::pull;
    }
    return locks > bodyCount();
}

void PieceProblem::addBody(size_t body) {
    const BodySolverData& data = m_frame.list.bodyData[body];
    const ConeBody& added = m_solver.bodies().emplace_back(coneBodyOf(data, m_frame.states[body]));
    StartInertia& kept = m_startInertia.emplace_back();
    for (int k = 0; k < 3; ++k) {
        kept.own[k] = added.inertia[k];
        kept.inverse[k] = added.inverseInertia[k];
    }
    m_hasGyroscopicTorque |= data.hasGyroscopicTorque;
}

void PieceProblem::takeInJoiningPoints(bool takeAll) {
    for (size_t i = m_piece.edgeBegin; i < m_piece.edgeEnd; ++i) {
        IslandEdge& link = m_island.edges[i];
        const unsigned added = takeAll ? link.excludedPoints() : link.joiningPoints;
        if (!added) continue;
        addPoints(int(i), added, true);
        link.includedPoints |= added;
    }
    assemble();
    // Зазоры и плечи новых точек сверятся с позами тел перед ближайшим толчком.
    m_travelSinceRefresh = std::numeric_limits<Real>::infinity();
}

// Точки points касания link — в задачу: к площадке той же пары тел, пока в ней есть место, иначе в новую.
// isFresh — касание ещё не давило, и по прошлым импульсам не сказать, что делает точка.
void PieceProblem::addPoints(int link, unsigned points, bool isFresh) {
    const Contact& contact = contactOf(link);
    const ContactSnapshot snapshot = snapshotOf(contact);
    const Real slideShareB = slideShareOnB(m_frame.list, contact);
    for (int k = 0; k < contact.pointCount; ++k) {
        if (!(points >> k & 1)) continue;
        const bool isSamePair = !m_origins.empty() && m_origins.back().joint < 0 && m_origins.back().a == contact.a() &&
                                m_origins.back().b == contact.b();
        if (!isSamePair || m_solver.patches().back().pointCount == kPointsPerPatch) addPatch(m_island.edges[link]);

        ConePatch& patch = m_solver.patches().back();
        PatchOrigin& origin = m_origins.back();
        const int lane = patch.pointCount++;
        putPointInPatch(snapshot, k, contact, isFresh, patch, lane);
        copyLane(snapshot.armA, k, origin.armA, lane);
        copyLane(snapshot.armB, k, origin.armB, lane);
        origin.separation[lane] = snapshot.separation[k];
        origin.live[lane] = 1;
        origin.slideShareB[lane] = slideShareB;
        origin.middleY[lane] = snapshot.middleY;
        origin.middleZ[lane] = snapshot.middleZ;
        origin.link[lane] = link;
        origin.point[lane] = k;
    }
}

// Новая пустая площадка для пары тел касания link; −1 у площадки — тело без массы.
KP_FORCE_INLINE void PieceProblem::addPatch(const IslandEdge& link) {
    const Contact& contact = m_frame.list.contacts[link.contact];
    placeBetween(contact.a(), link.a, contact.b(), link.b);
}

KP_FORCE_INLINE void PieceProblem::placeBetween(int bodyA, int memberA, int bodyB, int memberB) {
    ConePatch& patch = m_solver.patches().emplace_back();
    PatchOrigin& origin = m_origins.emplace_back();
    origin.a = bodyA;
    origin.b = bodyB;
    origin.supports.a = m_supports.add(m_frame.bodies[size_t(origin.a)]);
    origin.supports.b = m_supports.add(m_frame.bodies[size_t(origin.b)]);
    patch.a = memberA < 0 ? -1 : m_island.members[memberA].indexInPiece;
    patch.b = memberB < 0 ? -1 : m_island.members[memberB].indexInPiece;
}

void PieceProblem::addJoint(const IslandJoint& link) {
    const PointLockRow& row = (*m_frame.jointRows)[link.row];
    if (row.isLine) {
        addLines(link);
        return;
    }
    placeBetween(row.a, link.a, row.b, link.b);
    ConePatch& patch = m_solver.patches().back();
    PatchOrigin& origin = m_origins.back();
    const JointStart start = placeJoint((*m_frame.joints)[row.index], row, m_frame.bodies, patch);
    origin.joint = link.row;
    origin.armA = start.armA;
    origin.armB = start.armB;
    origin.gap = start.gap;
    for (int k = 0; k < patch.pointCount; ++k) origin.live[k] = 1;
}

void PieceProblem::addLines(const IslandJoint& link) {
    const PointLockRow& row = (*m_frame.jointRows)[link.row];
    m_lines.push_back(readLineJoint((*m_frame.joints)[row.index], row, m_frame.bodies, m_frame.h));
    const LineJoint& joint = m_lines.back();
    for (int patchIndex = 0; patchIndex < joint.patchCount(); ++patchIndex) {
        placeBetween(row.a, link.a, row.b, link.b);
        ConePatch& patch = m_solver.patches().back();
        PatchOrigin& origin = m_origins.back();
        origin.joint = link.row;
        origin.line = int(m_lines.size()) - 1;
        origin.firstLane = patchIndex * 4;
        const SubstepPair poses{stateOf(origin.a, origin.supports.a), stateOf(origin.b, origin.supports.b)};
        placeLines(joint, origin.firstLane, poses, patch);
        readLineImpulses(joint, origin.firstLane, row, patch);
        origin.armA = patch.rail;
        origin.armB = patch.armB;
        for (int k = 0; k < patch.pointCount; ++k) origin.live[k] = 1;
    }
}

// Площадки сочленений стоят первыми.
size_t PieceProblem::jointPatchCount() const {
    size_t count = 0;
    while (count < m_origins.size() && m_origins[count].joint >= 0) ++count;
    return count;
}

// Сдвиги тел на всех этапах — нули: этапы, которые пройдёт накат, ничего не запишут, а остров прочтёт и их.
void PieceProblem::clearDisplacements() {
    for (size_t stage = 0; stage < m_frame.stageCount(); ++stage)
        for (size_t i = 0; i < bodyCount(); ++i) m_island.displacement(stage, m_island.memberOf(m_piece, i)) = {};
}

// Подшаг острова длиннее подшага кадра в substepRatio раз: прибавки скорости, затухание и импульсы — на него.
void PieceProblem::lengthenSubstep() {
    const Real ratio = m_frame.substepRatio;
    for (ConeBody& body : m_solver.bodies()) {
        body.gain = all(ratio) * body.gain;
        body.damp = {1 / (1 + ratio * (1 / body.damp.linear - 1)), 1 / (1 + ratio * (1 / body.damp.angular - 1))};
    }
    for (ConePatch& patch : m_solver.patches()) patch.impulse = all(ratio) * patch.impulse;
}

// Готовит решатель: скорость точек от движущихся опор, затем разложение (build) и наименьшее из наибольших плеч.
void PieceProblem::assemble() {
    for (size_t i = 0; i < m_origins.size(); ++i) {
        const PatchOrigin& origin = m_origins[i];
        ConePatch& patch = m_solver.patches()[i];
        if (origin.line >= 0)
            refreshLines(origin, patch);
        else if (origin.supports.any())
            m_supports.movePoints(origin.supports, origin.live, patch.armA, patch.armB, patch);
    }
    m_solver.build(m_frame.h, m_isLooped);

    m_smallestArm = std::numeric_limits<Real>::infinity();
    for (const ConeBody& body : m_solver.bodies()) {
        if (body.largestArm > 0) m_smallestArm = std::min(m_smallestArm, body.largestArm);
    }
}

// Прибавляет к инерции least, нужной телам площадки сочленения, то, чего требует её натяжение.
void PieceProblem::addPull(const PatchOrigin& origin, const ConePatch& patch, StepArray<Vector3>& least) const {
    const Lanes force = sums(patch.isLine ? toWorld(patch, patch.impulse) : patch.impulse);
    const Real impulse = sqrt(sum(force * force));
    const auto add = [&](int place, int body, const Lanes3& arms) {
        if (size_t(place) >= bodyCount()) return;
        const Vector3 arm = (1 / Real(patch.pointCount)) * unpacked(sums(arms));
        least[place] += swayInertia(m_frame.bodies[size_t(body)].orientation.conjugate().rotate(arm), impulse,
                                    float(m_frame.h));
    };
    add(patch.a, origin.a, origin.armA);
    add(patch.b, origin.b, origin.armB);
}

bool PieceProblem::steadyJoints(Real margin, StepArray<ConeSolver::Twist>& velocities) {
    StepArray<Vector3> least(bodyCount());
    for (size_t i = 0; i < m_origins.size(); ++i)
        if (m_origins[i].joint >= 0) addPull(m_origins[i], m_solver.patches()[i], least);

    StepArray<int> raisedBodies;
    for (size_t i = 0; i < bodyCount(); ++i) {
        const size_t body = bodyAt(i);
        BodySolverData& data = m_linkedBodies[i];
        const Vector3 raisedLeast = margin * least[i];
        const Vector3 needed = Real(0.5) * least[i]; // least взята с двойным запасом
        const Vector3 inertia = toReal(data.principalInertia);
        if (!(needed.x > inertia.x || needed.y > inertia.y || needed.z > inertia.z)) continue;
        raiseInertia(data, m_frame.bodies[body].orientation, raisedLeast);
        const ConeBody raised = coneBodyOf(data, m_frame.states[body]);
        for (int k = 0; k < 3; ++k) {
            m_startInertia[i].own[k] = raised.inertia[k];
            m_startInertia[i].inverse[k] = raised.inverseInertia[k];
        }
        velocities[i].angular = combineRows(m_solver.bodies()[i].inertia, velocities[i].angular); // момент импульса
        raisedBodies.push_back(int(i));
    }
    if (raisedBodies.empty()) return false;
    rotateInertia();
    for (const int i : raisedBodies)
        velocities[i].angular = combineRows(m_solver.bodies()[i].inverseInertia, velocities[i].angular);
    m_solver.patchesRefreshed(true);
    return true;
}

void PieceProblem::storeImpulses() {
    m_frictionTotals.assign(m_piece.edgeEnd - m_piece.edgeBegin, FrictionTotal{});
    for (size_t i = 0; i < m_origins.size(); ++i) {
        const PatchOrigin& origin = m_origins[i];
        const ConePatch& patch = m_solver.patches()[i];
        if (origin.line >= 0) {
            storeLineImpulses(m_lines[size_t(origin.line)], origin.firstLane, patch, m_frame.states[size_t(origin.a)],
                              (*m_frame.jointRows)[size_t(origin.joint)]);
            continue;
        }
        if (origin.joint >= 0) {
            storeJointImpulse(patch, m_frame.states[origin.a], m_frame.states[origin.b],
                              (*m_frame.jointRows)[origin.joint]);
            continue;
        }
        const Lanes3 impulse = all(1 / m_frame.substepRatio) * patch.impulse; // в касании — за подшаг кадра
        const Lanes3 arm = toAxes(patch, origin.armA);
        const Lanes3 friction = impulse.y * patch.axes[1] + impulse.z * patch.axes[2];
        const Lanes twist = (arm.y - origin.middleY) * impulse.z - (arm.z - origin.middleZ) * impulse.y;
        for (int k = 0; k < patch.pointCount; ++k) {
            contactOf(origin.link[k]).impulse.normal[origin.point[k]] = float(impulse.x[k]);
            FrictionTotal& total = m_frictionTotals[size_t(origin.link[k]) - m_piece.edgeBegin];
            total.tangent += Vector3{friction.x[k], friction.y[k], friction.z[k]};
            total.twist += twist[k];
        }
    }

    for (size_t i = m_piece.edgeBegin; i < m_piece.edgeEnd; ++i) {
        if (!m_island.edges[i].includedPoints) continue;
        const FrictionTotal& total = m_frictionTotals[i - m_piece.edgeBegin];
        contactOf(int(i)).impulse.tangent = toFloat(total.tangent);
        contactOf(int(i)).impulse.twist = float(total.twist);
    }
}

} // namespace kp
