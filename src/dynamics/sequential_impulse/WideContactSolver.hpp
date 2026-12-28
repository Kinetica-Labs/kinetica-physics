#pragma once
// Проходы по касаниям, восемь площадок одной командой: решатель, собранный с AVX2. Файл .cpp собран с AVX2,
// поэтому здесь — только вызовы. Поштучный решатель тех же проходов — ScalarContactSolver; точный решатель
// островов (cone_solver/) — другой и отдельный.

#include "ContactList.hpp"
#include "SubstepSettings.hpp"
#include "ContactSchedule.hpp"

#include <memory>

namespace kp {

struct StageRunner;
class EnergyGuard;

struct WideContactSolver {
    virtual ~WideContactSolver() = default;
    virtual int wideContacts() const = 0; // касаний, решаемых по восемь
    // Один проход по всем пачкам кадра, уровень за уровнем расписания.
    virtual void run(ContactList& list, StepArray<BodyState>& states, const SubstepSettings& step, SolverPass pass,
                     StageRunner& runner) = 0;
    // Площадки пар, которые от них ушли, ищутся заново (ContactNow.hpp).
    virtual void renewDrifted(ContactList& list, const std::vector<Body>& bodies, const StepArray<BodyState>& states,
                              const SubstepSettings& step, StageRunner& runner) = 0;
    // Сдвиг поз подвижных тел, кроме тел островов точного решателя.
    virtual void integratePoses(StepArray<BodyState>& states, const StepArray<BodySolverData>& bodyData, float h,
                                float maxSpin, StageRunner& runner) = 0;
    // Импульсы каждого острова — в его долю (страховка энергии, EnergyGuard).
    virtual void scaleImpulses(const ContactList& list, const EnergyGuard& guard) = 0;
    // Импульсы — обратно в касания.
    virtual void storeImpulses(ContactList& list) = 0;
};

// Готовит пачки расписания к решению: площадки пачек по восемь — в Packet, остальные — в list.scalar.
std::unique_ptr<WideContactSolver> makeWideContactSolver(ContactList& list, const ContactSchedule& schedule,
                                                         const SubstepSettings& step);

} // namespace kp
