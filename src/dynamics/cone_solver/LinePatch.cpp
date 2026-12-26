#include "LinePatch.hpp"

#include "JointPatch.hpp"
#include "math/FloatLanes.hpp"

#include "joints/BallAndSocketJoint.hpp"
#include "joints/DistanceJoint.hpp"
#include "joints/ElasticWeldJoint.hpp"
#include "joints/SingleFreedomJoint.hpp"
#include "joints/TetherJoint.hpp"

#include <algorithm>
#include <limits>

namespace kp {
namespace {

constexpr Real kUnbounded = std::numeric_limits<Real>::infinity();
constexpr int kLanesPerPatch = 4;
// Точки у кривой: доля радиуса её кривизны. В самом центре кривизны у точки не было бы направления хода.
constexpr Real kMostTurnPerSpread = Real(0.25);

// Места импульсов: у каждого механизма своё, чтобы импульс прошлого кадра не достался другому.
enum Slot { kEnds = 0, kHold = 4, kMotor = 6, kFriction = 8, kLimit = 10, kSpring = 12 };

Quaternion turnOf(const BodyState& state) {
    const auto& turn = state.deltaRotation;
    return {turn.scalarPart, turn.vectorPart.x, turn.vectorPart.y, turn.vectorPart.z};
}

void setLane(Lanes3& to, int lane, Vector3 from) {
    to.x[lane] = from.x;
    to.y[lane] = from.y;
    to.z[lane] = from.z;
}

// Пружина с демпфером на подшаг h: импульс −(stiffness · растяжение + drag · скорость).
struct LineSpring {
    Real stiffness, drag;
};

// Сила берётся по растяжению в начале толчка: такая схема не теряет энергию колебаний, но устойчива, только пока
// h² k K < 4 — 2 h c K, где K — подвижность, 1/кг (Hairer, Lubich, Wanner, «Geometric Numerical Integration», I.1).
// Поэтому жёсткость, которую подшаг не различает, уменьшается: k / (1 + n h² k K / (4 − 2 d)), где n — сколько пружин
// делят тело, d = h c K / (1 + n h c K) < 1.
LineSpring springOver(Real h, Real stiffness, Real damping, Real mobility, int springsAtBody) {
    const Real shared = Real(springsAtBody) * mobility * h;
    const Real drag = h * damping / (1 + shared * damping);
    const Real budget = 4 - 2 * shared * drag / h;
    return {h * stiffness / (1 + shared * h * stiffness / budget), drag};
}

// Ответ точки на единичный импульс, 1/кг, не больше этого.
Real pointMobility(const Body& body, Vector3 arm) {
    const Vector3& inverse = body.mass.inverseInertia;
    return body.mass.inverseMass + arm.lengthSquare() * std::max({inverse.x, inverse.y, inverse.z});
}

// Ответ тела на единичный момент вокруг axis, 1/(кг·м²).
Real turnMobility(const Body& body, Vector3 axis) {
    const Vector3 own = body.orientation.rotateInverse(axis);
    const Vector3& inverse = body.mass.inverseInertia;
    return own.x * own.x * inverse.x + own.y * own.y * inverse.y + own.z * own.z * inverse.z;
}

// Плечо пары сил, которая держит наклон, м: радиус инерции тела поперёк главной оси сочленения frame. У тонкого стержня
// он во много раз больше радиуса вдоль стержня, и на том, малом, силы под тяжёлым грузом выходили бы огромными.
Real tiltSpread(const Body& body, Quaternion frame) {
    const Real mobility = std::max(turnMobility(body, frame.rotate({0, 1, 0})),
                                   turnMobility(body, frame.rotate({0, 0, 1})));
    return mobility > 0 && body.mass.inverseMass > 0 ? sqrt(body.mass.inverseMass / mobility)
                                                     : std::numeric_limits<Real>::infinity();
}

// Собирает полосы сочленения. x — главная ось, d — расстояние точек от неё и от середины.
class LineBuilder {
public:
    LineBuilder(LineJoint& joint, const Joint& source, const Body& a, const Body& b)
        : m_joint(joint),
          m_frameA(a.orientation * source.frameA),
          m_frameB(b.orientation * source.frameB),
          m_anchorA(a.orientation.rotate(source.anchorA)),
          m_anchorB(b.orientation.rotate(source.anchorB)),
          m_spread(jointSpread(a, b)) {
        if (joint.path) m_spread = std::min(m_spread, kMostTurnPerSpread / joint.path->path().largestCurvature());
        joint.centers = b.position - a.position;
        joint.y = m_frameA.rotate({0, 1, 0});
        joint.z = m_frameA.rotate({0, 0, 1});
        joint.turnedY = m_frameB.rotate({0, 1, 0});
    }

    // Главная ось тела b остаётся на главной оси тела a: две точки на ней, у каждой две прямые поперёк.
    void lockAxis() {
        for (const Real end : {Real(1), Real(-1)})
            for (const Vector3& axis : {Vector3{0, 1, 0}, Vector3{0, 0, 1}}) lock({end, 0, 0}, axis);
    }
    // Точка тела b остаётся на главной оси тела a.
    void lockAcross() {
        for (const Vector3& axis : {Vector3{0, 1, 0}, Vector3{0, 0, 1}}) lock({}, axis);
    }
    void lockTravel() { lock({}, {1, 0, 0}); }
    void lockTurn() {
        lock({0, 1, 0}, {0, 0, 1});
        lock({0, -1, 0}, {0, 0, -1});
    }

    void lockPoint() {
        for (const Vector3& axis : {Vector3{1, 0, 0}, Vector3{0, 1, 0}, Vector3{0, 0, 1}}) lock({}, axis);
    }
    // То же одной полосой. У тела, идущего вслед за кривой, вторая спорила бы с остальными: шесть прямых на пять
    // запертых свобод сходятся там лишь до второго порядка, и сила между ними росла бы и тормозила тело.
    void lockTurnOnce() { lock({0, 1, 0}, {0, 0, 1}); }
    // Крестовина: ось z тела b остаётся в плоскости, перпендикулярной оси y тела a.
    void lockCross() { lock({}, {0, 0, 1}, {0, 1, 0}); }
    // Наклон не больше halfAngle: пара сил на оси конуса толкает ось тела b назад.
    void limitTilt(const Body& a, const Body& b, Real halfAngle) {
        m_joint.coneAxisA = m_frameA.rotate({1, 0, 0});
        m_joint.coneAxisB = m_frameB.rotate({1, 0, 0});
        m_joint.coneHalfAngle = halfAngle;
        const Real spread = std::min(tiltSpread(a, m_frameA), tiltSpread(b, m_frameB));
        int slot = kLimit;
        for (const Real end : {Real(1), Real(-1)}) {
            LineJoint::Lane& lane = add(slot++, {}, {}, {});
            lane.isOnA = true;
            lane.lever = spread;
            lane.coneEnd = end;
            lane.highest = kUnbounded;
        }
    }
    // Упругая сварка: точка заперта, а повороту вокруг каждой оси мешает пара сил с жёсткостью k / 2d² у каждой силы.
    void lockElastically(const ElasticWeldJoint& weld) {
        lockPoint();
        m_joint.weldFrameA = m_frameA;
        m_joint.weldFrameB = m_frameB;
        const Real share = 1 / (2 * m_spread * m_spread);
        const Real stiffness[3] = {weld.stiffness.x, weld.stiffness.y, weld.stiffness.z};
        const Real damping[3] = {weld.damping.x, weld.damping.y, weld.damping.z};
        for (int axis = 0; axis < 3; ++axis) {
            if (stiffness[axis] <= 0 && damping[axis] <= 0) continue;
            for (const Real end : {Real(1), Real(-1)}) {
                LineJoint::Lane& lane = add(m_joint.count, {}, {}, {});
                lane.isOnA = true;
                lane.lever = end * m_spread;
                lane.bendAxis = axis;
                lane.elasticity = share * stiffness[axis];
                lane.viscosity = share * damping[axis];
                lane.lowest = -kUnbounded;
                lane.highest = kUnbounded;
            }
        }
    }
    void lockLength(Real length) {
        lock({}, {1, 0, 0});
        m_joint.lanes[m_joint.count - 1].rodLength = length;
    }

    // Привязь: точка тела b тянется к точке тела a по всем трём осям.
    void pull(const LineSpring& spring) {
        int slot = 0;
        for (const Vector3& axis : {Vector3{1, 0, 0}, Vector3{0, 1, 0}, Vector3{0, 0, 1}}) {
            LineJoint::Lane& lane = add(slot++, {}, {}, axis);
            stretch(lane, spring, 1);
            lane.startStretch = lane.axis.dot(m_joint.centers + lane.armB - lane.armA);
        }
    }
    // Пружина с демпфером вдоль свободы.
    void pushBySpring(const LineSpring& spring, Real startStretch) {
        const int first = m_joint.count;
        push(kSpring, 0, 0, 0);
        const Real share = m_joint.isAngular ? 1 / (2 * m_spread) : Real(1);
        for (int k = first; k < m_joint.count; ++k) {
            stretch(m_joint.lanes[k], spring, share);
            m_joint.lanes[k].startStretch = startStretch;
        }
    }

    // Сила вдоль свободы (или пара сил — момент) в границах lowest … highest, Н·с или Н·м·с.
    void push(int slot, Real lowest, Real highest, Real speed, Real side = 0) {
        if (!m_joint.isAngular) {
            LineJoint::Lane& lane = add(slot, {}, {}, {side < 0 ? Real(-1) : Real(1), 0, 0});
            setBounds(lane, lowest, highest, speed, side);
            return;
        }
        for (const Real end : {Real(1), Real(-1)}) {
            LineJoint::Lane& lane = add(slot++, {0, end, 0}, {0, end, 0}, {0, 0, side < 0 ? -end : end});
            lane.isOnA = true;
            lane.lever = m_spread;
            lane.turningArm = m_frameA.rotate({0, end * m_spread, 0});
            const Real share = 1 / (2 * m_spread);
            setBounds(lane, share * lowest, share * highest, m_spread * speed, side);
        }
    }

private:
    // Точки — в осях сочленения своих тел, в долях m_spread; прямая — в осях тела a.
    LineJoint::Lane& add(int slot, Vector3 offsetA, Vector3 offsetB, Vector3 axis) {
        LineJoint::Lane& lane = m_joint.lanes[m_joint.count++];
        lane.armA = m_anchorA + m_frameA.rotate(m_spread * offsetA);
        lane.armB = m_anchorB + m_frameB.rotate(m_spread * offsetB);
        lane.axis = m_frameA.rotate(axis);
        lane.offset = m_spread * offsetA;
        lane.direction = axis;
        lane.slot = slot;
        return lane;
    }
    void lock(Vector3 offset, Vector3 axis) { lock(offset, offset, axis); }
    void lock(Vector3 offsetA, Vector3 offsetB, Vector3 axis) {
        LineJoint::Lane& lane = add(m_joint.count, offsetA, offsetB, axis);
        lane.isPlaced = true;
        lane.lowest = -kUnbounded;
        lane.highest = kUnbounded;
    }
    // Момент k θ + c ω делится между двумя точками, share — 1/м; скорость точки — ω · m_spread.
    static void stretch(LineJoint::Lane& lane, const LineSpring& spring, Real share) {
        lane.isSpring = true;
        lane.stiffness = share * spring.stiffness;
        lane.drag = share * spring.drag / lane.lever;
    }
    static void setBounds(LineJoint::Lane& lane, Real lowest, Real highest, Real speed, Real side) {
        lane.lowest = lowest;
        lane.highest = highest;
        lane.speed = speed;
        lane.isLimit = side != 0;
    }

    LineJoint& m_joint;
    Quaternion m_frameA, m_frameB;
    Vector3 m_anchorA, m_anchorB;
    Real m_spread; // м
};

// Насколько координата сочленения изменилась с начала кадра: м или рад.
Real coordinateChange(const LineJoint& joint, const LineJoint::Lane& lane, const PairNow& now) {
    if (joint.isAngular) {
        const Vector3 y = now.turnB.rotate(joint.turnedY);
        const Real change = atan2(y.dot(now.turnA.rotate(joint.z)), y.dot(now.turnA.rotate(joint.y))) -
                            joint.startCoordinate;
        return change > kPi ? change - 2 * kPi : change < -kPi ? change + 2 * kPi : change;
    }
    const Vector3 offset = now.centers + now.turnB.rotate(lane.armB) - now.turnA.rotate(lane.armA);
    const Vector3 startOffset = joint.centers + lane.armB - lane.armA;
    const Real change = now.turnA.rotate(lane.axis).dot(offset) - lane.axis.dot(startOffset);
    return lane.isLimit ? joint.side * change : change; // прямая предела смотрит от него
}

// Ось наклона n = x_a × x_b, силы — вдоль x_a × n: момент пары равен −n.
LaneNow placeOnCone(const LineJoint& joint, const LineJoint::Lane& lane, const PairNow& now) {
    constexpr Real kParallelSine = Real(1e-7); // при меньшем направления наклона нет, годится любое
    LaneNow to;
    to.tiltAxisA = now.turnA.rotate(joint.coneAxisA);
    to.tiltAxisB = now.turnB.rotate(joint.coneAxisB);
    const Vector3 across = to.tiltAxisA.cross(to.tiltAxisB);
    const Real sine = across.length();
    const Vector3 n = sine > kParallelSine ? (1 / sine) * across : now.turnA.rotate(joint.z);
    to.turningArm = (lane.coneEnd * lane.lever) * to.tiltAxisA;
    to.axis = lane.coneEnd * to.tiltAxisA.cross(n);
    to.rail = now.turnA.rotate(lane.armA) + to.turningArm;
    to.armB = to.rail - now.centers;
    to.gap = lane.lever * (joint.coneHalfAngle - atan2(sine, to.tiltAxisA.dot(to.tiltAxisB)));
    return to;
}

// Оси пары сил повёрнуты на половину изгиба: при плоском изгибе момент тогда — ровно производная энергии по углу.
LaneNow placeOnWeld(const LineJoint& joint, const LineJoint::Lane& lane, const PairNow& now) {
    const Quaternion frameA = now.turnA * joint.weldFrameA;
    const Vector3 bend = rotationVector(frameA.conjugate() * (now.turnB * joint.weldFrameB));
    const Quaternion middle = frameA * Quaternion::fromRotationVector(Real(0.5) * bend);
    const Vector3 axes[3] = {middle.rotate({1, 0, 0}), middle.rotate({0, 1, 0}), middle.rotate({0, 0, 1})};
    const Real bends[3] = {bend.x, bend.y, bend.z};
    const Real spread = abs(lane.lever);
    LaneNow to;
    to.turningArm = lane.lever * axes[(lane.bendAxis + 1) % 3];
    to.axis = (lane.lever / spread) * axes[(lane.bendAxis + 2) % 3];
    to.rail = now.turnA.rotate(lane.armA) + to.turningArm;
    to.armB = to.rail - now.centers;
    to.stretch = spread * bends[lane.bendAxis];
    return to;
}

LaneNow placeOnLine(const LineJoint& joint, const LineJoint::Lane& lane, const PairNow& now) {
    if (lane.coneEnd != 0) return placeOnCone(joint, lane, now);
    if (lane.isElastic()) return placeOnWeld(joint, lane, now);

    LaneNow to;
    to.rail = now.turnA.rotate(lane.armA);
    to.turningArm = now.turnA.rotate(lane.turningArm);
    to.armB = lane.isOnA ? to.rail - now.centers : now.turnB.rotate(lane.armB);
    to.axis = now.turnA.rotate(lane.axis);

    if (lane.rodLength > 0) { // стержень держит вдоль себя, как бы ни повернулся
        const Vector3 span = now.centers + to.armB - to.rail;
        if (const Real length = span.length(); length > kEpsilon * lane.rodLength) to.axis = (1 / length) * span;
    }

    if (lane.isSpring || lane.isLimit) to.change = coordinateChange(joint, lane, now);
    if (lane.isLimit) to.gap = lane.lever * (joint.gap + joint.side * to.change);
    return to;
}

// Ползун или шарнир: запертые направления, привод, трение и предел хода.
void addFreedom(LineJoint& joint, LineBuilder& builder, const SingleFreedomJoint& freedom, const Body& a, const Body& b,
                Real h, int springsAtBody) {
    joint.isAngular = freedom.angular();
    if (joint.path && joint.path->rotation == PathRotation::Free) {
        builder.lockAcross();
    } else {
        builder.lockAxis();
        if (joint.isAngular) builder.lockTravel();
        else if (joint.path && joint.path->rotation == PathRotation::FollowPath) builder.lockTurnOnce();
        else builder.lockTurn();
    }

    joint.startCoordinate = freedom.coordinate(a, b);

    if (freedom.hasMotor()) {
        const Real most = h * freedom.driveStrength;
        builder.push(kMotor, -most, most, freedom.motorSpeed());
    }
    if (freedom.friction > 0) builder.push(kFriction, -h * freedom.friction, h * freedom.friction, 0);
    if (freedom.stiffness > 0 || freedom.damping > 0) {
        const Vector3 axis = joint.y.cross(joint.z);
        const Real mobility = joint.isAngular ? turnMobility(a, axis) + turnMobility(b, axis) : joint.mobility;
        builder.pushBySpring(springOver(h, freedom.stiffness, freedom.damping, mobility, springsAtBody),
                             joint.startCoordinate - freedom.restPosition);
    }
    if (freedom.limited()) {
        const LimitGap limit = freedom.limitGap(a, b);
        joint.side = limit.side;
        joint.gap = limit.gap;
        builder.push(kLimit, 0, kUnbounded, 0, limit.side);
    }
}

// Сочленение без привода и пределов хода: чем оно держит тела, говорит lock.
void addLock(LineBuilder& builder, LineLock lock, const Joint& source, const Body& a, const Body& b, Real h,
             Real mobility, int springsAtBody) {
    switch (lock) {
    case LineLock::axis: builder.lockAxis(); break;
    case LineLock::cross:
        builder.lockPoint();
        builder.lockCross();
        break;
    case LineLock::cone:
        builder.lockPoint();
        builder.limitTilt(a, b, static_cast<const BallAndSocketJoint&>(source).coneHalfAngle);
        break;
    case LineLock::length: builder.lockLength(static_cast<const DistanceJoint&>(source).length()); break;
    case LineLock::elastic: builder.lockElastically(static_cast<const ElasticWeldJoint&>(source)); break;
    case LineLock::pull: {
        const auto& tether = static_cast<const TetherJoint&>(source);
        builder.pull(springOver(h, tether.activeStiffness(), tether.activeDamping(), mobility, springsAtBody));
        break;
    }
    }
}

} // namespace

LineJoint readLineJoint(const Joint& source, const PointLockRow& row, const std::vector<Body>& bodies, Real h) {
    const Body& a = bodies[size_t(row.a)];
    const Body& b = bodies[size_t(row.b)];
    LineJoint joint;
    joint.path = dynamic_cast<const PathJoint*>(&source);
    joint.mobility = pointMobility(a, source.anchorA) + pointMobility(b, source.anchorB);
    LineBuilder builder(joint, source, a, b);

    if (const auto lock = source.lineLock()) {
        addLock(builder, *lock, source, a, b, h, joint.mobility, row.springsAtBody);
        return joint;
    }

    joint.orientationA = a.orientation;
    joint.orientationB = b.orientation;
    addFreedom(joint, builder, *source.singleFreedom(), a, b, h, row.springsAtBody);
    return joint;
}

void placeLines(const LineJoint& joint, int first, SubstepPair states, ConePatch& patch) {
    const PairNow now{turnOf(states.a), turnOf(states.b),
                      joint.centers + toReal(states.b.deltaPosition - states.a.deltaPosition)};
    patch.isJoint = patch.isLine = true;
    patch.pointCount = std::min(kLanesPerPatch, joint.count - first);
    patch.fresh = patch.friction = patch.separation = Lanes{};
    patch.axes[1] = patch.axes[2] = Lanes3{};

    for (int k = 0; k < patch.pointCount; ++k) {
        const LineJoint::Lane& lane = joint.lanes[first + k];
        const LaneNow place = joint.path ? placeOnPath(joint, lane, now) : placeOnLine(joint, lane, now);

        setLane(patch.axes[0], k, place.axis);
        setLane(patch.rail, k, place.rail);
        setLane(patch.armA, k, now.centers + place.armB);
        setLane(patch.armB, k, place.armB);
        setLane(patch.along, k, place.along);
        setLane(patch.turningArm, k, place.turningArm);
        setLane(patch.tiltAxisA, k, place.tiltAxisA);
        setLane(patch.tiltAxisB, k, place.tiltAxisB);

        patch.bend[k] = place.bend;
        patch.stretch[k] = place.stretch;
        patch.lineGap[k] = place.gap;
        patch.rodLength[k] = lane.rodLength;
        patch.isPlaced[k] = lane.isPlaced;
        patch.drag[k] = lane.drag;
        patch.elasticity[k] = lane.elasticity;
        patch.viscosity[k] = lane.viscosity;

        const Real pull = lane.stiffness * (lane.startStretch + place.change);
        patch.lowest[k] = lane.isSpring ? -pull : lane.lowest;
        patch.highest[k] = lane.isSpring ? -pull : lane.highest;
    }
}

void readLineImpulses(const LineJoint& joint, int first, const PointLockRow& row, ConePatch& patch) {
    for (int k = 0; k < patch.pointCount; ++k) patch.impulse.x[k] = row.laneImpulses[joint.lanes[first + k].slot];
}

void storeLineImpulses(const LineJoint& joint, int first, const ConePatch& patch, const BodyState& a,
                       PointLockRow& row) {
    if (first == 0) {
        row.linearImpulse = row.angularImpulse = {};
        row.freedomImpulse = 0;
        std::fill(std::begin(row.laneImpulses), std::end(row.laneImpulses), 0.0f);
    }
    const Vector3 anchor = turnOf(a).rotate(toReal(row.armA));
    for (int k = 0; k < patch.pointCount; ++k) {
        const auto laneOf = [&](const Lanes3& from) { return Vector3{from.x[k], from.y[k], from.z[k]}; };
        const Vector3 impulse = patch.impulse.x[k] * laneOf(patch.axes[0]);
        const LineJoint::Lane& lane = joint.lanes[first + k];
        row.laneImpulses[lane.slot] = float(patch.impulse.x[k]);
        const bool actsAlongFreedom = !lane.isPlaced && !lane.isElastic();
        if (actsAlongFreedom)
            row.freedomImpulse += float(patch.impulse.x[k] * lane.lever * (lane.isLimit ? joint.side : Real(1)));
        row.linearImpulse = row.linearImpulse + toFloat(impulse);
        row.angularImpulse = row.angularImpulse + toFloat((laneOf(patch.armA) - anchor).cross(impulse));
    }
}

} // namespace kp
