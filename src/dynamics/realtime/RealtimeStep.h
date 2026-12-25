#pragma once
// Основной шаг мира (StepMethod::Realtime): находит касания, решает их и двигает тела на dt.
//
// Один кадр записан в RealtimeStep.cpp сверху вниз. Здесь — то, что живёт между кадрами: касания с их импульсами
// (с них начинается следующий кадр), расписание касаний по потокам, стоящие острова и импульсы сочленений.

#include <collision/ContactPair.h>
#include "collision/ContactSearch.h"
#include <dynamics/StepSettings.h>
#include <dynamics/StepStage.h>
#include "dynamics/islands/RestingIslands.h"
#include "dynamics/sequential_impulse/ContactSchedule.h"
#include <joints/JointReaction.h>

namespace kp {

struct FrameData;
struct StageRunner;

class RealtimeStep {
public:
    void run(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt, const StepSettings& settings,
             const SleepRule& sleep, const StageObserver& observer);
    void clear() { *this = RealtimeStep{}; }
    bool started() const { return m_started; }

    RestingIslands& resting() { return m_resting; }
    const RestingIslands& resting() const { return m_resting; }
    const std::vector<JointReaction>& reactions() const { return m_reactions; } // сочленений за последний кадр

    // Для приборов.
    int solvedContacts() const { return int(m_now.edges.size()); }
    int solvedPoints() const;
    int wideContacts() const { return m_wideContacts; } // касаний, решённых по восемь
    bool reusedSchedule() const { return m_schedule.reused; }

    // Тело посреди кадра (StepObserver): скорости решателя, сдвиг и поворот от позы начала кадра.
    struct LiveBody {
        Vector3 linearVelocity, angularVelocity, shift;
        Quaternion turn;
    };
    bool liveBody(size_t body, LiveBody& out) const; // false — вне кадра
    // Касания последнего кадра парами тел; точки — в мире, по позам его начала.
    void observe(std::vector<ContactPair>& pairs) const;

private:
    void findContacts(FrameData& frame, StageRunner runner);
    void solveFrame(FrameData& frame, const SleepRule& sleep, StageRunner runner);

    ContactSearch m_contactSearch;
    ContactSearch::FrameContacts m_now, m_last; // касания этого и прошлого кадра
    ContactSchedule m_schedule;
    RestingIslands m_resting;
    std::vector<std::vector<Real>> m_jointImpulses;
    std::vector<JointReaction> m_reactions;
    bool m_started = false;
    int m_wideContacts = 0;
    const LaneBodyState<float>* m_live = nullptr; // состояния тел идущего кадра
    size_t m_liveCount = 0;
};

} // namespace kp
