#pragma once
// Шаг M: поиск касаний, решатель и итог кадра (Frame.cpp). Между кадрами живут касания с их импульсами, порядок их обхода и какие острова
// стоят.

#include <collision/ContactPair.h>
#include <dynamics/StepStage.h>
#include <dynamics/box_step/ContactSchedule.h>
#include <dynamics/box_step/RestingIslands.h>
#include <dynamics/box_step/ShapePairs.h>
#include <dynamics/time_stepping/SoftStep.h>
#include <joints/JointReaction.h>

namespace kp {

class BoxStep {
public:
    void run(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt, const SoftStep& settings, const SleepRule& sleep,
             const StageObserver& observer);
    bool started() const { return m_started; }
    int wideContacts() const { return m_wideContacts; }
    bool reusedSchedule() const { return m_schedule.reused; }
    int solvedContacts() const { return int(m_now.edges.size()); }
    int solvedPoints() const;
    void clear() { *this = BoxStep{}; }
    // Тело посреди кадра для приборов (StepObserver): скорости решателя, сдвиг и поворот от позы начала кадра.
    struct LiveBody { Vector3 v, w, shift; Quaternion turn; };
    bool live(size_t body, LiveBody& out) const; // false — вне кадра

private:
    friend class World;
    friend class StepObserver;
    // Касания последнего кадра — как пары тел: точки — в мире, по позам его начала.
    void observe(std::vector<ContactPair>& pairs) const;

    ShapePairSearch m_geometry;
    ShapePairSearch::Touching m_now, m_last; // касания кадра и прошлого
    boxstep::ContactSchedule m_schedule;
    RestingIslands m_resting;
    std::vector<std::vector<Real>> m_jointImpulses;
    std::vector<JointReaction> m_reactions; // реакции сочленений за последний кадр (World::reaction)
    bool m_started = false;
    int m_wideContacts = 0;
    const boxstep::State<float>* m_live = nullptr;
    size_t m_liveCount = 0;
};

} // namespace kp
