#pragma once
// Покой — неподвижная точка шага: остров, который за кадр не сдвинулся и силы которого уравновешены, при тех же телах и касаниях
// даст в следующем кадре то же самое. Считать его незачем, пока не изменится хоть одно из них. Порога времени здесь нет, и тело, которое
// ещё падает, не застынет: силы, не уравновешенные за кадр, видны сразу. Сон — тот же покой, только наступает он по порогу (SleepRule):
// масса и импульсы касаний у спящих на месте, а будит их то же, что и стоящих.

#include <body/Body.h>
#include <dynamics/box_step/ContactGraph.h>
#include <joints/JointSet.h>
#include <math/StepMemory.h>

#include <limits>
#include <vector>

namespace kp {
class ShapePairSearch;
namespace boxstep {
class Islands;
template<class T> struct State;
}

// Остров засыпает, когда все его тела дольше time медленнее speed.
struct SleepRule {
    Real speed = 0;                                    // м/с, самой быстрой точки тела
    Real time = std::numeric_limits<Real>::infinity(); // с; бесконечность — сна нет
};

class RestingIslands {
public:
    struct Around { // кадр вокруг островов
        const std::vector<Body>& bodies;
        const JointSet& joints;
        boxstep::EdgeArray& edges;
        const boxstep::Islands& islands;
        ShapePairSearch& geometry;
    };
    // Какие острова стоят и в этом кадре: их тела не тронуты, массы, тяжесть и подшаг h, с, прежние, касания — те же, что в прошлом кадре
    // (before). У касаний стоящих островов подвижных тел нет: их никто не решает. С сочленениями стоят только спящие.
    void begin(const Around& frame, const boxstep::EdgeArray& before, Vector3 gravity, Real h);
    bool any() const { return m_any; }
    bool rests(int body) const { return m_rests[size_t(body)] != 0; }
    // Остров тела за этот кадр не сдвинулся; тела разных островов — из разных потоков.
    void settle(int id, const Body& body) { m_rests[size_t(id)] = 1, m_mass[size_t(id)] = Mass::of(body); }
    // Кто засыпает после кадра dt, с: тела остаются в позах его начала, а скорости их — ноль.
    void lull(const Around& frame, StepArray<boxstep::State<float>>& states, const SleepRule& rule, Real dt);
    bool asleep(size_t body) const { return body < m_asleep.size() && m_asleep[body]; }
    int asleep() const;
    void wake(size_t body) { if (asleep(body)) m_rests[body] = m_asleep[body] = 0, m_quiet[body] = 0; } // остров проснётся в начале кадра

private:
    struct Mass {
        Vector3 inverseInertia;
        Real inverse = 0;
        static Mass of(const Body& body) { return {body.mass.inverseInertia, body.mass.inverseMass}; }
        bool operator==(const Mass& other) const;
    };
    void wakeAll();
    StepArray<char> disturbed(const Around& frame, size_t knownJoints) const;

    std::vector<unsigned char> m_rests, m_asleep; // по телам
    std::vector<Real> m_quiet;                    // с: сколько тело медленнее порога сна
    std::vector<Mass> m_mass;                     // масса стоящего тела, когда оно встало
    Vector3 m_gravity;
    Real m_h = 0;
    size_t m_joints = 0;                          // сочленений в прошлом кадре
    bool m_any = false;
};

} // namespace kp
