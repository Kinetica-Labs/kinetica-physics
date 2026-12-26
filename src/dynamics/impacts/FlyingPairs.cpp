#include "FlyingPairs.hpp"
#include "math/Tolerances.hpp"

#include <algorithm>

namespace kp {
namespace {

constexpr int kMeetingSteps = 4;           // уточнений мига встречи
constexpr Real kMeetingError = Real(1e-8); // м: ближе уточнять незачем
constexpr Real kLateMeeting = Real(1.25);  // кадров: встречи позже этого не уточняются — в кадр они не попадут
constexpr Real kLoaded = Real(0.5);        // м/с²: груз — это когда более лёгкое тело держат хотя бы с таким ускорением

} // namespace

FlyingPairs::FlyingPairs(const Frame& frame) : m_frame(frame) {
    const EdgeArray& edges = m_frame.list.edges;
    for (size_t begin = 0, end = 0; begin < edges.size(); begin = end) {
        bool isElastic = false, isActive = false;
        for (; end < edges.size() && edges[end].a == edges[begin].a && edges[end].b == edges[begin].b; ++end) {
            isElastic |= edges[end].hasRestitution;
            isActive |= edges[end].isActive();
        }
        if (isActive) m_pairs.push_back({edges[begin].a, edges[begin].b, begin, end, isElastic});
    }
    launchBodies();
}

// Полёты в начале кадра. Тело, которое что-то держит — касание или сочленение, — само собой не разгоняется: его вес
// несёт опора.
void FlyingPairs::launchBodies() {
    m_flights.resize(m_frame.states.size());
    for (const Joint& joint : m_frame.joints)
        for (const int body : {joint.a, joint.b}) m_flights[size_t(body)].isJointed = true;
    StepArray<unsigned char> isHeld(m_flights.size(), 0);
    for (const ContactEdge& edge : m_frame.list.edges)
        if (edge.hadImpulse) isHeld[size_t(edge.a)] = isHeld[size_t(edge.b)] = 1;

    for (size_t i = 0; i < m_flights.size(); ++i) {
        m_flights[i].velocity = toReal(m_frame.states[i].linearVelocity);
        m_flights[i].spin = toReal(m_frame.states[i].angularVelocity);
        if (!isHeld[i] && !m_flights[i].isJointed)
            m_flights[i].acceleration = Real(m_frame.step.inverseH) * toReal(m_frame.list.bodyData[i].linearGain);
    }
}

void FlyingPairs::linkToBodies() {
    m_firstPair.assign(m_flights.size() + 1, 0);
    for (const BodyPair& pair : m_pairs)
        for (const int body : {pair.a, pair.b}) ++m_firstPair[size_t(body)];
    int total = 0;
    for (int& end : m_firstPair) {
        total += end;
        end = total;
    }
    m_pairsOfBody.resize(2 * m_pairs.size());
    for (size_t i = m_pairs.size(); i-- > 0;)
        for (const int body : {m_pairs[i].a, m_pairs[i].b}) m_pairsOfBody[size_t(--m_firstPair[size_t(body)])] = int(i);
}

FlyingPairs::PairNumbers FlyingPairs::pairsOf(int body) const {
    const int* numbers = m_pairsOfBody.data();
    return {numbers + m_firstPair[size_t(body)], numbers + m_firstPair[size_t(body) + 1]};
}

ImpactBody FlyingPairs::bodyAt(int body, Real t) const {
    const FreeFlight& flight = m_flights[size_t(body)];
    const BodySolverData& data = m_frame.list.bodyData[size_t(body)];
    const Quaternion turn = flight.turnAt(t);
    const auto column = [&](Vector3 axis) {
        return turn.rotate(toReal(data.inverseInertia.apply(toFloat(turn.rotateInverse(axis)))));
    };
    return {flight.velocityAt(t), flight.spin, data.inverseMass,
            Matrix3x3::fromColumns(column({1, 0, 0}), column({0, 1, 0}), column({0, 0, 1}))};
}

FlyingPairs::Instant FlyingPairs::instantAt(const Contact& contact, Real t) const {
    const FreeFlight& a = flight(contact.a());
    const FreeFlight& b = flight(contact.b());
    return {contact.pinnedA ? a.turnAt(t) : Quaternion(), contact.pinnedB ? b.turnAt(t) : Quaternion(),
            b.shiftAt(t) - a.shiftAt(t), a.velocityAt(t), b.velocityAt(t)};
}

// Каждая поверхность несёт свою точку: закреплённая поворачивается вместе с телом, а по круглому телу точка катится
// и остаётся под его центром.
FlyingPairs::PointMotion FlyingPairs::motionAt(const Contact& contact, size_t k, const Instant& instant) const {
    const Vector3 normal = toReal(contact.normal);
    const Vector3 startGap = Real(contact.points[k].separation) * normal;
    const Vector3 startA = toReal(contact.points[k].armA) - Real(0.5) * startGap;
    const Vector3 startB = toReal(contact.points[k].armB) + Real(0.5) * startGap;
    const Vector3 onA = contact.pinnedA ? instant.turnA.rotate(startA) : startA;
    const Vector3 onB = contact.pinnedB ? instant.turnB.rotate(startB) : startB;
    const Vector3 gap = startGap + instant.shift + ((onB - startB) - (onA - startA));

    // Тела бьют в одной общей точке. Вдоль нормали она посередине зазора, а поперёк скольжение берёт на себя одно из
    // плеч (slideShareOnB).
    const Real separation = normal.dot(gap);
    const Vector3 half = (separation / 2) * normal;
    const Vector3 slide = gap - separation * normal;
    const Real shareB = slideShareOnB(m_frame.list, contact);
    const Vector3 armA = onA + half + (1 - shareB) * slide;
    const Vector3 armB = onB - half - shareB * slide;
    const Vector3 velocity = (instant.velocityB + flight(contact.b()).spin.cross(armB)) -
                             (instant.velocityA + flight(contact.a()).spin.cross(armA));
    return {armA, armB, separation, normal.dot(velocity)};
}

FlyingPairs::Touch FlyingPairs::touchAt(const BodyPair& pair, Real t) const {
    Touch touch;
    for (size_t c = pair.firstContact; c < pair.endContact; ++c) {
        const Contact& contact = m_frame.list.contacts[c];
        const Instant instant = instantAt(contact, t);
        for (size_t k = 0; k < contact.pointCount; ++k) {
            const PointMotion point = motionAt(contact, k, instant);
            if (point.separation > kTogether) continue;
            const Vector3 normal = toReal(contact.normal);
            touch.points.push_back({0, 0, point.armA, point.armB, normal, contact.friction, contact.restitution});
            touch.closingSpeed = std::max(touch.closingSpeed, -point.normalVelocity);
        }
    }
    return touch;
}

bool FlyingPairs::isLoaded(const BodyPair& pair) const {
    float impulse = 0; // за подшаг, Н·с
    for (size_t c = pair.firstContact; c < pair.endContact; ++c)
        for (const float each : m_frame.list.contacts[c].impulse.normal) impulse += each;
    const float inverseMass = std::max(m_frame.list.bodyData[size_t(pair.a)].inverseMass,
                                       m_frame.list.bodyData[size_t(pair.b)].inverseMass);
    return Real(impulse * inverseMass * m_frame.step.inverseH) >= kLoaded;
}

Real FlyingPairs::meetingTime(const BodyPair& pair, Real now) const {
    Real earliest = kNever;
    for (size_t c = pair.firstContact; c < pair.endContact; ++c) {
        const Contact& contact = m_frame.list.contacts[c];
        if (closingBound(contact) <= Real(m_frame.step.bounceSpeed)) continue;
        const Instant instant = instantAt(contact, now);
        for (size_t k = 0; k < contact.pointCount; ++k)
            earliest = std::min(earliest, meetingTime(contact, k, now, motionAt(contact, k, instant)));
    }
    return earliest;
}

// Быстрее этого точки касания за кадр не сойдутся, м/с. Дешёвый отсев: у стоящих тел дальше считать нечего.
Real FlyingPairs::closingBound(const Contact& contact) const {
    const FreeFlight& a = flight(contact.a());
    const FreeFlight& b = flight(contact.b());
    Real armSquareA = 0, armSquareB = 0;
    for (size_t k = 0; k < contact.pointCount; ++k) {
        armSquareA = std::max(armSquareA, toReal(contact.points[k].armA).lengthSquare());
        armSquareB = std::max(armSquareB, toReal(contact.points[k].armB).lengthSquare());
    }
    return (b.velocity - a.velocity).length() + m_frame.dt * (b.acceleration - a.acceleration).length() +
           sqrt(armSquareA) * a.spin.length() + sqrt(armSquareB) * b.spin.length();
}

// Когда встретятся поверхности в точке k, которая в миг now движется как start. Зазор в полёте почти парабола
// s + u T + a T² / 2; её корень уточняется по настоящему полёту.
Real FlyingPairs::meetingTime(const Contact& contact, size_t k, Real now, const PointMotion& start) const {
    const Real bounceSpeed = m_frame.step.bounceSpeed;
    const Real s = start.separation;
    const Real u = start.normalVelocity;
    if (s <= 0) return u < -bounceSpeed ? now : kNever;

    const Real a = normalAcceleration(contact, start);
    const Real speedSquared = u * u - 2 * a * s; // квадрат скорости встречи
    if (!(speedSquared > bounceSpeed * bounceSpeed) || (u > 0 && a >= 0)) return kNever;
    const Real speed = sqrt(speedSquared);
    Real t = now + (u > 0 ? (u + speed) / -a : 2 * s / (speed - u));
    for (int i = 0; i < kMeetingSteps && t <= kLateMeeting * m_frame.dt; ++i) {
        const PointMotion there = motionAt(contact, k, instantAt(contact, t));
        if (abs(there.separation) <= kMeetingError) break;
        if (there.normalVelocity < 0)
            t = std::max(now, t - there.separation / there.normalVelocity);
        else if (there.separation > 0)
            return kNever; // повернула, не дойдя
        else
            t = (now + t) / 2; // уже возвращается: поверхность была раньше
    }
    // К концу кадра ближе kTogether — уже касание: решатель взялся бы за него сам, без отскока.
    return t <= m_frame.dt + kTogether / speed ? t : kNever;
}

// Ускорение точки вдоль нормали: от ускорений тел и от поворота плеч.
Real FlyingPairs::normalAcceleration(const Contact& contact, const PointMotion& point) const {
    const FreeFlight& a = flight(contact.a());
    const FreeFlight& b = flight(contact.b());
    Vector3 acceleration = b.acceleration - a.acceleration;
    if (contact.pinnedA) acceleration -= a.spin.cross(a.spin.cross(point.armA));
    if (contact.pinnedB) acceleration += b.spin.cross(b.spin.cross(point.armB));
    return toReal(contact.normal).dot(acceleration);
}

} // namespace kp
