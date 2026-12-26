// Сочленение в начале кадра — полосами, и импульсы полос: в начале кадра из сочленения, в конце — обратно в него.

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
constexpr Vector3 kX{1, 0, 0}, kY{0, 1, 0}, kZ{0, 0, 1}; // оси сочленения; x — главная
// Точки у кривой: доля радиуса её кривизны. В самом центре кривизны у точки не было бы направления хода.
constexpr Real kMostTurnPerSpread = Real(0.25);

// Места импульсов: у каждого механизма своё, чтобы импульс прошлого кадра не достался другому.
enum Slot { kMotor = 6, kFriction = 8, kLimit = 10, kSpring = 12 };

// Пружина с демпфером на подшаг: импульс −(stiffness · растяжение + drag · скорость).
struct LineSpring {
    Real stiffness, drag;
};

// Чем толкает привод, трение или предел: импульс за подшаг, Н·с или Н·м·с, и скорость, которую он держит, м/с или
// рад/с. side — сторона предела, как у LimitGap; ноль — не предел.
struct Push {
    Real lowest, highest;
    Real speed = 0, side = 0;
};

// Ответ точки на единичный импульс, 1/кг, не больше этого.
Real pointMobility(const Body& body, Vector3 arm) {
    return body.mass.inverseMass + arm.lengthSquare() * body.mass.inverseInertia.largest();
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
    const Real mobility = std::max(turnMobility(body, frame.rotate(kY)), turnMobility(body, frame.rotate(kZ)));
    return mobility > 0 && body.mass.inverseMass > 0 ? sqrt(body.mass.inverseMass / mobility) : kUnbounded;
}

// Собирает полосы сочленения: addFreedom — у ползуна, шарнира и пути, addLock — у остальных.
class LineBuilder {
public:
    LineBuilder(LineJoint& joint, const Joint& source, const PointLockRow& row, const std::vector<Body>& bodies,
                Real h)
        : m_joint(joint),
          m_source(source),
          m_a(bodies[size_t(row.a)]),
          m_b(bodies[size_t(row.b)]),
          m_h(h),
          m_springsAtBody(row.springsAtBody),
          m_frameA(m_a.orientation * source.frameA),
          m_frameB(m_b.orientation * source.frameB),
          m_anchorA(m_a.orientation.rotate(source.anchorA)),
          m_anchorB(m_b.orientation.rotate(source.anchorB)),
          m_spread(jointSpread(m_a, m_b)) {
        joint.path = dynamic_cast<const PathJoint*>(&source);
        if (joint.path) m_spread = std::min(m_spread, kMostTurnPerSpread / joint.path->path().largestCurvature());
        joint.centers = m_b.position - m_a.position;
        joint.y = m_frameA.rotate(kY);
        joint.z = m_frameA.rotate(kZ);
        joint.turnedY = m_frameB.rotate(kY);
        joint.orientationA = m_a.orientation;
        joint.orientationB = m_b.orientation;
    }

    // Сочленение без привода и пределов хода.
    void addLock(LineLock lock) {
        switch (lock) {
        case LineLock::axis: lockAxis(); break;
        case LineLock::cross: lockPoint(), lockCross(); break;
        case LineLock::cone: lockPoint(), limitTilt(static_cast<const BallAndSocketJoint&>(m_source)); break;
        case LineLock::length: lockLength(static_cast<const DistanceJoint&>(m_source)); break;
        case LineLock::elastic: lockPoint(), resistBending(static_cast<const ElasticWeldJoint&>(m_source)); break;
        case LineLock::pull: pullTogether(static_cast<const TetherJoint&>(m_source)); break;
        }
    }

    // Одна свобода: всё прочее заперто, а по ней работают привод, трение, пружина и предел.
    void addFreedom(const SingleFreedomJoint& freedom) {
        m_joint.isAngular = freedom.angular();
        m_joint.startCoordinate = freedom.coordinate(m_a, m_b);
        lockAllButFreedom();

        if (freedom.hasMotor()) {
            const Real most = m_h * freedom.driveStrength;
            push(kMotor, {-most, most, freedom.motorSpeed()});
        }
        if (freedom.friction > 0) push(kFriction, {-m_h * freedom.friction, m_h * freedom.friction});
        if (freedom.stiffness > 0 || freedom.damping > 0) pushBySpring(freedom);
        if (freedom.limited()) {
            const LimitGap limit = freedom.limitGap(m_a, m_b);
            m_joint.side = limit.side;
            m_joint.gap = limit.gap;
            push(kLimit, {0, kUnbounded, 0, limit.side});
        }
    }

private:
    void lockAllButFreedom() {
        const PathJoint* path = m_joint.path;
        if (path && path->rotation == PathRotation::Free) return lockAcross();
        lockAxis();
        if (m_joint.isAngular) {
            lock({}, kX); // шарниру запирается и ход вдоль оси
            return;
        }
        lock(kY, kZ); // ползуну запирается и поворот вокруг оси: пара сил
        // Телу, которое поворачивается вслед за кривой, хватает одной силы. Вторая спорила бы с остальными: шесть
        // прямых на пять запертых свобод сходятся там лишь до второго порядка, и сила между ними росла бы и тормозила
        // тело.
        if (!path || path->rotation != PathRotation::FollowPath) lock({0, -1, 0}, {0, 0, -1});
    }
    // Главная ось тела b остаётся на главной оси тела a: две точки на ней, у каждой две прямые поперёк.
    void lockAxis() {
        for (const Real end : {Real(1), Real(-1)})
            for (const Vector3& axis : {kY, kZ}) lock({end, 0, 0}, axis);
    }
    // Точка тела b остаётся на главной оси тела a.
    void lockAcross() {
        for (const Vector3& axis : {kY, kZ}) lock({}, axis);
    }
    void lockPoint() {
        for (const Vector3& axis : {kX, kY, kZ}) lock({}, axis);
    }
    // Крестовина: ось z тела b остаётся в плоскости, перпендикулярной оси y тела a.
    void lockCross() { lock({}, kZ, kY); }
    void lockLength(const DistanceJoint& rod) { lock({}, kX).rodLength = rod.length(); }

    // Наклон не больше coneHalfAngle: пара сил на оси конуса толкает ось тела b назад.
    void limitTilt(const BallAndSocketJoint& ball) {
        m_joint.coneAxisA = m_frameA.rotate(kX);
        m_joint.coneAxisB = m_frameB.rotate(kX);
        m_joint.coneHalfAngle = ball.coneHalfAngle;
        const Real spread = std::min(tiltSpread(m_a, m_frameA), tiltSpread(m_b, m_frameB));
        int slot = kLimit;
        for (const Real end : {Real(1), Real(-1)}) {
            LineJoint::Lane& lane = add(slot++, {}, {}, {});
            lane.isOnA = true;
            lane.lever = spread;
            lane.coneEnd = end;
            lane.highest = kUnbounded;
        }
    }

    // Упругая сварка: повороту вокруг каждой оси мешает пара сил с жёсткостью k / 2d² у каждой силы.
    void resistBending(const ElasticWeldJoint& weld) {
        m_joint.weldFrameA = m_frameA;
        m_joint.weldFrameB = m_frameB;
        const Real share = 1 / (2 * m_spread * m_spread);
        for (int axis = 0; axis < 3; ++axis) {
            if (weld.stiffness[axis] <= 0 && weld.damping[axis] <= 0) continue;
            for (const Real end : {Real(1), Real(-1)}) {
                LineJoint::Lane& lane = add(m_joint.count, {}, {}, {});
                lane.isOnA = true;
                lane.lever = end * m_spread;
                lane.bendAxis = axis;
                lane.elasticity = share * weld.stiffness[axis];
                lane.viscosity = share * weld.damping[axis];
                lane.lowest = -kUnbounded;
                lane.highest = kUnbounded;
            }
        }
    }

    // Привязь: точка тела b тянется к точке тела a по всем трём осям.
    void pullTogether(const TetherJoint& tether) {
        const LineSpring spring = springOver(tether.activeStiffness(), tether.activeDamping(), mobilityOfPoints());
        for (const Vector3& axis : {kX, kY, kZ}) {
            LineJoint::Lane& lane = add(m_joint.count, {}, {}, axis);
            stretch(lane, spring, 1);
            lane.startStretch = lane.axis.dot(m_joint.centers + lane.armB - lane.armA);
        }
    }

    // Пружина с демпфером вдоль свободы.
    void pushBySpring(const SingleFreedomJoint& freedom) {
        const Vector3 axis = m_joint.y.cross(m_joint.z);
        const Real mobility =
            m_joint.isAngular ? turnMobility(m_a, axis) + turnMobility(m_b, axis) : mobilityOfPoints();
        const LineSpring spring = springOver(freedom.stiffness, freedom.damping, mobility);

        const int first = m_joint.count;
        push(kSpring, {0, 0});
        const Real share = m_joint.isAngular ? 1 / (2 * m_spread) : Real(1);
        for (int k = first; k < m_joint.count; ++k) {
            stretch(m_joint.lanes[k], spring, share);
            m_joint.lanes[k].startStretch = m_joint.startCoordinate - freedom.restPosition;
        }
    }

    // Сила берётся по растяжению в начале толчка: такая схема не теряет энергию колебаний, но устойчива, только пока
    // h² k K < 4 — 2 h c K, где K — подвижность, 1/кг (Hairer, Lubich, Wanner, «Geometric Numerical Integration»,
    // I.1). Поэтому жёсткость, которую подшаг не различает, уменьшается: k / (1 + n h² k K / (4 − 2 d)), где n —
    // сколько пружин делят тело, d = h c K / (1 + n h c K) < 1.
    LineSpring springOver(Real stiffness, Real damping, Real mobility) const {
        const Real shared = Real(m_springsAtBody) * mobility * m_h;
        const Real drag = m_h * damping / (1 + shared * damping);
        const Real budget = 4 - 2 * shared * drag / m_h;
        return {m_h * stiffness / (1 + shared * m_h * stiffness / budget), drag};
    }
    // Ответ точек сочленения на единичный импульс, 1/кг, не больше этого.
    Real mobilityOfPoints() const {
        return pointMobility(m_a, m_source.anchorA) + pointMobility(m_b, m_source.anchorB);
    }

    // Момент k θ + c ω делится между двумя точками, share — 1/м; скорость точки — ω · m_spread.
    static void stretch(LineJoint::Lane& lane, const LineSpring& spring, Real share) {
        lane.isSpring = true;
        lane.stiffness = share * spring.stiffness;
        lane.drag = share * spring.drag / lane.lever;
    }

    // Сила вдоль свободы; у шарнира — пара сил, то есть момент.
    void push(int slot, const Push& by) {
        const Real sign = by.side < 0 ? Real(-1) : Real(1);
        if (!m_joint.isAngular) {
            setBounds(add(slot, {}, {}, {sign, 0, 0}), by);
            return;
        }
        const Real share = 1 / (2 * m_spread);
        for (const Real end : {Real(1), Real(-1)}) {
            LineJoint::Lane& lane = add(slot++, {0, end, 0}, {0, end, 0}, {0, 0, sign * end});
            lane.isOnA = true;
            lane.lever = m_spread;
            lane.turningArm = m_frameA.rotate({0, end * m_spread, 0});
            setBounds(lane, {share * by.lowest, share * by.highest, m_spread * by.speed, by.side});
        }
    }
    static void setBounds(LineJoint::Lane& lane, const Push& by) {
        lane.lowest = by.lowest;
        lane.highest = by.highest;
        lane.speed = by.speed;
        lane.isLimit = by.side != 0;
    }

    // Точки — в осях сочленения своих тел, в долях m_spread; прямая — в осях тела a.
    LineJoint::Lane& lock(Vector3 offset, Vector3 axis) { return lock(offset, offset, axis); }
    LineJoint::Lane& lock(Vector3 offsetA, Vector3 offsetB, Vector3 axis) {
        LineJoint::Lane& lane = add(m_joint.count, offsetA, offsetB, axis);
        lane.isPlaced = true;
        lane.lowest = -kUnbounded;
        lane.highest = kUnbounded;
        return lane;
    }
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

    LineJoint& m_joint;
    const Joint& m_source;
    const Body &m_a, &m_b;
    Real m_h; // с: подшаг
    int m_springsAtBody;
    Quaternion m_frameA, m_frameB; // оси сочленения и плечи его точки в осях мира
    Vector3 m_anchorA, m_anchorB;
    Real m_spread; // м: от главной оси и от середины до точек, которые держат поворот
};

} // namespace

LineJoint readLineJoint(const Joint& source, const PointLockRow& row, const std::vector<Body>& bodies, Real h) {
    LineJoint joint;
    LineBuilder builder(joint, source, row, bodies, h);
    if (const auto lock = source.lineLock())
        builder.addLock(*lock);
    else
        builder.addFreedom(*source.singleFreedom());
    return joint;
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
        const Vector3 impulse = patch.impulse.x[k] * laneOf(patch.axes[0], k);
        const LineJoint::Lane& lane = joint.lanes[first + k];
        row.laneImpulses[lane.slot] = float(patch.impulse.x[k]);
        const bool actsAlongFreedom = !lane.isPlaced && !lane.isElastic();
        if (actsAlongFreedom)
            row.freedomImpulse += float(patch.impulse.x[k] * lane.lever * (lane.isLimit ? joint.side : Real(1)));
        row.linearImpulse = row.linearImpulse + toFloat(impulse);
        row.angularImpulse = row.angularImpulse + toFloat((laneOf(patch.armA, k) - anchor).cross(impulse));
    }
}

} // namespace kp
