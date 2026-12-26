#pragma once
// Тела кадра в свободном полёте и пары, которые касаются или могут встретиться. Отвечает, где точки пары в миг t,
// как быстро они сходятся и когда встретятся. Кто за кем бьёт, решает ImpactSequence.

#include "StruckPoint.hpp"
#include "body/FreeFlight.hpp"
#include "dynamics/sequential_impulse/ContactList.hpp"
#include "dynamics/sequential_impulse/SubstepSettings.hpp"
#include "joints/JointSet.hpp"

#include <limits>

namespace kp {

struct BodyPair { // два тела и все их касания: в списке касаний они стоят подряд
    int a, b;
    size_t firstContact, endContact;
    bool isElastic; // хотя бы одно касание с отскоком
    int other(int body) const { return body == a ? b : a; }
};

class FlyingPairs {
public:
    struct Frame { // что нужно знать о кадре
        const ContactList& list;
        const StepArray<BodyState>& states; // скорости в начале кадра
        const JointSet& joints;
        const SubstepSettings& step;
        Real dt; // с
    };
    struct Instant { // тела касания в некоторый миг полёта
        Quaternion turnA, turnB;
        Vector3 shift; // тела b относительно тела a, м
        Vector3 velocityA, velocityB;
    };
    struct PointMotion {     // точка касания в этот же миг
        Vector3 armA, armB;  // от центров масс тел a и b, м
        Real separation;     // м
        Real normalVelocity; // м/с; меньше нуля — тела сближаются
    };
    struct Touch {                           // точки пары, которые уже встретились
        SmallVector<ImpactPoint, 16> points; // без номеров тел
        Real closingSpeed = 0;               // наибольшая из скоростей сближения, м/с
    };
    struct PairNumbers { // пары одного тела
        const int *first, *last;
        const int* begin() const { return first; }
        const int* end() const { return last; }
    };
    static constexpr Real kNever = std::numeric_limits<Real>::infinity();

    explicit FlyingPairs(const Frame& frame);

    size_t size() const { return m_pairs.size(); }
    const BodyPair& operator[](size_t pair) const { return m_pairs[pair]; }
    // Пары каждого тела; до первого вызова pairsOf() их надо связать один раз.
    void linkToBodies();
    PairNumbers pairsOf(int body) const;

    bool isMovable(int body) const { return m_frame.list.bodyData[size_t(body)].inverseMass > 0; }
    FreeFlight& flight(int body) { return m_flights[size_t(body)]; }
    const FreeFlight& flight(int body) const { return m_flights[size_t(body)]; }
    ImpactBody bodyAt(int body, Real t) const;

    Instant instantAt(const Contact& contact, Real t) const;
    PointMotion motionAt(const Contact& contact, size_t k, const Instant& instant) const;
    Touch touchAt(const BodyPair& pair, Real t) const;
    // Первый миг не раньше now, когда пара встретится быстрее bounceSpeed; kNever — в этом кадре такого не будет.
    Real meetingTime(const BodyPair& pair, Real now) const;
    // Держала ли пара груз в прошлом кадре.
    bool isLoaded(const BodyPair& pair) const;

private:
    void launchBodies();
    Real meetingTime(const Contact& contact, size_t k, Real now, const PointMotion& start) const;
    Real closingBound(const Contact& contact) const;
    Real normalAcceleration(const Contact& contact, const PointMotion& point) const;

    const Frame m_frame;
    StepArray<BodyPair> m_pairs;
    StepArray<FreeFlight> m_flights;           // по телам
    StepArray<int> m_firstPair, m_pairsOfBody; // пары тела i — m_pairsOfBody[m_firstPair[i] … m_firstPair[i + 1])
};

} // namespace kp
