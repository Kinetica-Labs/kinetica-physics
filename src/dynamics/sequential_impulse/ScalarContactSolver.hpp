#pragma once
// Проходы по касаниям поштучно: каждая площадка решается сама, по формулам ContactKernel.hpp. Так идут пачки
// короче четырёх касаний и все касания на процессоре без AVX2; восемь площадок одной командой решает
// WideContactSolver.

#include "ContactList.hpp"
#include "SubstepSettings.hpp"

namespace kp {

// Готовит касание index к решению: его площадка ложится на место slot в list.scalar.
void prepareScalar(ContactList& list, const SubstepSettings& step, int index, int slot);
// Готовит все касания кадра; касание i ложится на место i.
void prepareScalarContacts(ContactList& list, const SubstepSettings& step);
// Один проход над одной площадкой; тела берутся из states и записываются обратно.
void scalarPass(ScalarContactConstraint& contact, StepArray<BodyState>& states, const SubstepSettings& step,
                SolverPass pass);
// Ищет площадку заново, если пара от неё ушла.
void renewScalar(ContactList& list, const std::vector<Body>& bodies, const StepArray<BodyState>& states,
                 const SubstepSettings& step, int slot);
// Импульсы площадки — обратно в касание.
void storeScalarImpulses(ContactList& list, const ScalarContactConstraint& contact);

} // namespace kp
