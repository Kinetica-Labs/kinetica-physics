#pragma once
// Покой и сон островов основного шага. Остров стоит, если за кадр не сдвинулся и силы на него уравновешены:
// пока тела, массы и касания те же, следующий кадр дал бы то же самое, и считать его незачем. Решатель
// принимает тела стоящего острова за неподвижную опору и касаний с ними не решает. Порога времени у покоя
// нет, и падающее тело не застынет: неуравновешенные силы видны сразу.
//
// Сон — тот же покой, но по порогу (SleepRule): остров, все тела которого дольше порога времени медленнее порога
// скорости, остаётся стоять, пока его не разбудят. Масса и импульсы касаний спящих хранятся на месте, поэтому
// разбудить их могут те же события, что и стоящих. В точном шаге сон свой, world/IslandSleep.hpp:
// там у спящего тела масса снята.

#include "body/Body.hpp"
#include "collision/ContactGraph.hpp"
#include "joints/JointSet.hpp"
#include "memory/StepMemory.hpp"

#include <limits>
#include <vector>

namespace kp {
class ContactSearch;
class Islands;
template<class T> struct LaneBodyState;

// Остров засыпает, когда все его тела дольше time медленнее speed.
struct SleepRule {
    Real speed = 0;                                    // м/с, самой быстрой точки тела
    Real time = std::numeric_limits<Real>::infinity(); // с; бесконечность — сна нет
};

class RestingIslands {
public:
    struct FrameContext { // всё, что кадр даёт покою и сну
        const std::vector<Body>& bodies;
        const JointSet& joints;
        EdgeArray& edges;
        const Islands& islands;
        ContactSearch& contactSearch;
    };

    // Находит острова, которые стоят и в этом кадре: тела не тронуты, массы, тяжесть и подшаг h (с) прежние,
    // касания те же, что в прошлом кадре (previous). Касания стоящих островов отключаются: подвижных тел у
    // них нет, их никто не решает. Остров с сочленением стоит, только если спит.
    void findResting(const FrameContext& frame, const EdgeArray& previous, Vector3 gravity, Real h);
    bool hasResting() const { return m_hasResting; }
    bool isResting(int body) const { return m_resting[size_t(body)] != 0; }

    // Остров тела за этот кадр не сдвинулся. Тела разных островов отмечаются из разных потоков.
    void markResting(int bodyIndex, const Body& body) {
        m_resting[size_t(bodyIndex)] = 1;
        m_mass[size_t(bodyIndex)] = Mass::of(body);
    }

    // Усыпляет острова после кадра длиной dt, с: тела остаются в позах его начала, а скорости их — ноль.
    void putToSleep(const FrameContext& frame, StepArray<LaneBodyState<float>>& states, const SleepRule& rule, Real dt);
    // Тело спит.
    bool asleep(size_t body) const { return body < m_asleep.size() && m_asleep[body]; }
    // Сколько тел спит.
    int asleepCount() const;

    // Будит тело; остальные тела его острова проснутся в начале следующего кадра (findResting).
    void wake(size_t body) {
        if (asleep(body)) {
            m_resting[body] = m_asleep[body] = 0;
            m_quietTime[body] = 0;
        }
    }

    // У тела исчезла опора или связь: следующий кадр решит его остров заново.
    void disturb(size_t body) {
        if (body < m_resting.size()) m_resting[body] = m_asleep[body] = 0, m_quietTime[body] = 0;
    }
    void forgetJoint(const Joint& joint, size_t index) {
        if (index < m_jointCount) --m_jointCount;
        disturb(size_t(joint.a));
        disturb(size_t(joint.b));
    }

private:
    struct Mass {
        Vector3 inverseInertia;
        Real inverseMass = 0;
        static Mass of(const Body& body) { return {body.mass.inverseInertia, body.mass.inverseMass}; }
        bool operator==(const Mass& other) const;
    };

    void wakeAll();
    void forgetOutdated(Vector3 gravity, Real h);
    StepArray<char> disturbedBodies(const FrameContext& frame, size_t knownJoints) const;
    StepArray<char> disturbedIslands(const FrameContext& frame, const EdgeArray& previous, size_t knownJoints) const;
    StepArray<char> restlessIslands(const FrameContext& frame, const SleepRule& rule) const;

    // По телам. Спящее тело стоит, но стоящее не обязательно спит.
    std::vector<unsigned char> m_resting; // 1: остров тела не решается
    std::vector<unsigned char> m_asleep;  // 1: остров тела спит
    std::vector<Real> m_quietTime;        // с: сколько тело подряд медленнее порога сна
    std::vector<Mass> m_mass;             // масса стоящего тела, когда оно встало

    Vector3 m_gravity;
    Real m_substep = 0;      // с; подшаг, за который посчитаны импульсы касаний
    size_t m_jointCount = 0; // сочленений в прошлом кадре
    bool m_hasResting = false;
};

} // namespace kp
