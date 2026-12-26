#pragma once
// Основной шаг мира (StepMethod::Realtime): находит касания, решает их и двигает тела на dt.
//
// Один кадр записан в RealtimeStep.cpp сверху вниз. Здесь — то, что живёт между кадрами: касания с их импульсами
// (с них начинается следующий кадр), расписание касаний по потокам, стоящие острова и импульсы сочленений.

#include "collision/ContactPair.hpp"
#include "collision/ContactSearch.hpp"
#include "dynamics/ContactForces.hpp"
#include "dynamics/StepSettings.hpp"
#include "dynamics/StepStage.hpp"
#include "dynamics/RestingIslands.hpp"
#include "dynamics/sequential_impulse/ContactSchedule.hpp"
#include "joints/JointReaction.hpp"

namespace kp {

struct FrameData;
struct StageRunner;

class RealtimeStep {
public:
    void run(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt, const StepSettings& settings,
             const SleepRule& sleep, const StageObserver& observer);
    void clear() { *this = RealtimeStep{}; }
    bool started() const { return m_started; }
    // Тело или сочленение уходит из мира (World::removeBody): импульсы его забыты, соседи разбужены.
    void forgetBody(int body);
    void forgetJoint(const Joint& joint, size_t index);

    RestingIslands& resting() { return m_resting; }
    const RestingIslands& resting() const { return m_resting; }
    const std::vector<JointReaction>& reactions() const { return m_reactions; } // сочленений за последний кадр

    // Для приборов.
    int solvedContacts() const { return int(m_now.edges.size()); }
    int solvedPoints() const;
    int wideContacts() const { return m_wideContacts; } // касаний, решённых по восемь
    bool reusedSchedule() const { return m_schedule.reused; }

    // Касания последнего кадра парами тел; точки — в мире, по позам его начала.
    void observe(std::vector<ContactPair>& pairs) const;
    // Силы в их точках в конце кадра: импульс последнего подшага, делённый на его время.
    void observe(ContactForces& forces) const;

private:
    void runStages(FrameData& frame, const SleepRule& sleep);
    void findContacts(FrameData& frame, StageRunner runner);
    void solveFrame(FrameData& frame, const SleepRule& sleep, StageRunner runner);

    ContactSearch m_contactSearch;
    ContactSearch::FrameContacts m_now, m_last; // касания этого и прошлого кадра
    ContactSchedule m_schedule;
    RestingIslands m_resting;
    std::vector<std::vector<Real>> m_jointImpulses;
    std::vector<JointReaction> m_reactions;
    bool m_started = false;
    Real m_substepTime = 0; // с, в последнем кадре
    int m_wideContacts = 0;
};

} // namespace kp
