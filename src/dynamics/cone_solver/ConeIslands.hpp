#pragma once
// Острова, где опора и трение решаются вместе и точно (ConeSolver), а не проходами по касаниям.
//
// Остров проходит все подшаги кадра сам, одним потоком: проходы не видят его касаний, а общий подшаг не трогает
// его тел. Острова сгруппированы в задания: одно задание решает один поток. Файл .cpp собран с AVX2,
// поэтому здесь — только вызовы.

#include "dynamics/linkage/PointLockRow.hpp"
#include "dynamics/sequential_impulse/ContactList.hpp"
#include "dynamics/sequential_impulse/SubstepSettings.hpp"
#include "dynamics/RestingIslands.hpp"
#include "joints/JointSet.hpp"
#include "threads/FrameScheduler.hpp"

#include <memory>

namespace kp {

class Islands;

// По чему решают, какие касания точные: касания и сочленения кадра, скорости тел, тяжесть.
struct ContactPlanInput {
    const ContactList& list;
    const StepArray<BodyState>& states;
    const JointSet& joints;
    const Islands& islands;
    Float3 up;          // навстречу тяжести, длины 1; без тяжести — ноль
    float h;            // подшаг, с
    float supportRatio; // с какого отношения масс вес не доносят проходы (StepSettings::supportRatio)
};

// Какие острова решаются точно, а какие — проходами (ConePlan.cpp).
// Для каждого касания — ключ его острова в точном решателе (подвижное тело острова с наименьшим номером) или −1,
// если касание решают проходы. Ползуны и приводы точных островов узнают ключ здесь же (PointLockRow::coneIsland): у их
// острова касаний может и не быть. Пусто — точных островов нет. Острова, где точек больше maxPoints, он не берёт.
StepArray<int> planConeIslands(const ContactPlanInput& input, StepArray<PointLockRow>& jointRows,
                               std::size_t maxPoints, const StageRunner& runner);

struct ConeIslands {
    virtual ~ConeIslands() = default;
    virtual std::size_t jobs() const = 0; // число заданий; в каждом — один большой остров или несколько малых
    // Решает острова задания job за все frameSubsteps подшагов кадра. Скорости и сдвиги тел пишет в states,
    // импульсы — в касания list; острова, которые за кадр не сдвинулись, отмечает в resting.
    virtual void solve(std::size_t job, ContactList& list, const std::vector<Body>& bodies,
                       StepArray<BodyState>& states, const SubstepSettings& step, float maxSpin, int frameSubsteps,
                       const JointSet& joints, StepArray<PointLockRow>& jointRows, RestingIslands& resting) = 0;
};

// Собирает задания для threads потоков; islandOf — ответ planConeIslands: ключ острова каждого касания или −1. Ключ
// острова сочленения — PointLockRow::coneIsland.
std::unique_ptr<ConeIslands> makeConeIslands(const ContactList& list, const StepArray<int>& islandOf,
                                             const StepArray<PointLockRow>& jointRows, std::size_t threads);

} // namespace kp
