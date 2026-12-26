#pragma once
// Решает касания кадра: делит их между решателями и проходит все подшаги.
//
// Каждое касание решает ровно один из трёх:
//   остров целиком — точный решатель, опора и трение вместе (cone_solver/ConeIslands.hpp);
//   высокий столбик в прочих островах — точный блок, по разу за подшаг (cone_solver/Pillars.hpp);
//   всё остальное — проходы по касаниям, до восьми площадок одной командой (sequential_impulse/).
//
// Острова точного решателя не делят тел ни между собой, ни с остальными, поэтому каждый проходит все подшаги
// сам, отдельным заданием. Остальные тела идут общим подшагом (substep).

#include "FrameData.hpp"
#include "JointSolver.hpp"
#include "dynamics/cone_solver/ConeIslands.hpp"
#include "dynamics/cone_solver/Pillars.hpp"
#include "dynamics/sequential_impulse/EnergyGuard.hpp"
#include "dynamics/sequential_impulse/WideContactSolver.hpp"

#include <memory>
#include <optional>

namespace kp {

class FrameSolver {
public:
    FrameSolver(FrameData& frame, const ContactSchedule& schedule, RestingIslands& resting)
        : m_frame(frame), m_schedule(schedule), m_resting(resting) {}

    // Кто решает какое касание.
    const ContactPlan& planContacts(const Islands& islands, StepArray<PointLockRow>& joints, const StageRunner& runner);
    // Данные решателей; расписание касаний к этому времени составлено по плану.
    void prepare(const Islands& islands, const StepArray<PointLockRow>& joints);
    void runSubsteps(JointSolver& jointSolver, StageRunner runner);
    // Импульсы — обратно в касания: с них начнёт следующий кадр.
    void storeImpulses(const StageRunner& runner);

    int wideContacts() const { return m_wide ? m_wide->wideContacts() : 0; } // касаний, решённых по восемь

private:
    void giveJointsToConeIslands(const Islands& islands, StepArray<PointLockRow>& joints);
    void buildSolvers(const StepArray<PointLockRow>& joints);
    void markConeIslandBodies(const StepArray<PointLockRow>& joints);
    void substep(JointSolver& jointSolver, StageRunner& runner);
    void applyForces(StageRunner& runner);
    void solveContacts(SolverPass pass, StageRunner& runner);
    void scaleImpulses();
    void startFreeTurns(StageRunner& runner);
    void integratePoses(StageRunner& runner);
    void finishFreeTurns(StageRunner& runner);

    FrameData& m_frame;
    const ContactSchedule& m_schedule;
    RestingIslands& m_resting;

    ContactPlan m_plan;
    StepArray<int> m_supports;                  // касания, где тяжёлое тело стоит на лёгком (HeavyOnLight.cpp)
    std::unique_ptr<ConeIslands> m_coneIslands; // острова точного решателя
    std::unique_ptr<Pillars> m_pillars;         // столбики среди проходов
    std::unique_ptr<WideSolver> m_wide;         // проходы по восемь площадок; без AVX2 пусто
    std::optional<EnergyGuard> m_guard;
    StepArray<Float3> m_spinsAfterTurn; // угловые скорости тел после поворота за подшаг, рад/с (startFreeTurns)
    bool m_hasSharedSubstep = false;
};

} // namespace kp
