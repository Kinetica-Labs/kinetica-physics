#pragma once
// Страховка энергии для проходов по касаниям: касания энергии не прибавляют. Проходы решают их приближённо, и
// после удара тёплый старт может подбросить столбик целиком: его движения как одного тела проходы не видят.
// Поэтому после касаний каждого подшага считается полная энергия острова — энергия движения плюс энергия в
// поле сил; работа сил берётся на том сдвиге, который тела сделают с найденными скоростями. Если энергия
// выросла, все импульсы касаний острова умножаются на одну долю — наибольшую, с которой энергия прежняя
// (proofs/lean, share_keeps_energy): общий импульс не теряется, трение остаётся в конусе.
//
// Точный ответ проверку проходит всегда: с ним энергия убывает на ½ |δ + p|², где δ и p — прибавки скорости
// от сил и от касаний. Так держат устойчивость силовой отдачи в робототехнике (passivity observer, Hannaford,
// Ryu 2002). Острова с сочленениями и с движущейся опорой не проверяются: энергию там вправе прибавить
// привод.

#include "ContactList.h"
#include "dynamics/islands/Islands.h"
#include "math/FrameScheduler.h"

namespace kp {

class EnergyGuard {
public:
    EnergyGuard(const ContactList& list, const std::vector<Body>& bodies, const JointSet& joints,
                const Islands& islands);
    // Запоминает скорости тел [begin, end), когда силы уже приложены, а касания ещё нет.
    void recordFreeVelocities(const StepArray<BodyState>& states, size_t begin, size_t end);
    // Вызывается после касаний подшага, до сдвига тел. Возвращает, уменьшены ли импульсы каких-то островов;
    // во сколько раз — impulseFraction.
    bool limitEnergyGrowth(StepArray<BodyState>& states, const StageRunner& runner);
    float impulseFraction(const ContactEdge& edge) const { return m_impulseFraction[m_islands.of(edge)]; }

private:
    // Данные тела для проверки. Одна строка кэша: проверка обходит все тела каждый подшаг.
    struct alignas(64) BodyEnergy {
        float mass = 0;
        float before = 0;               // удвоенная энергия движения до сил, Дж
        Float3 inertia;                 // главные моменты, кг·м²
        Rotation<float> pose;           // оси тела в начале кадра: по ним же решатель взял инерцию
        Float3 linearGain, angularGain; // прибавка скорости от сил за подшаг
        // Скалярное произведение двух движений в норме энергии: m a·b + Σ Iᵢ ωAᵢ ωBᵢ.
        float energyProduct(Float3 linearA, Float3 angularA, Float3 linearB, Float3 angularB) const;
    };
    struct Velocities {
        Float3 linear, angular;
    };
    // Тела [begin, end) подряд, все одного острова; island — меньшее тело острова.
    struct BodyRun {
        int island, begin, end;
    };
    struct EnergySums {
        double grown = 0;  // удвоенный прирост энергии, Дж
        double before = 0; // удвоенная энергия до сил, Дж
    };

    void appendToRun(int island, int body);
    EnergySums sumEnergyGrowth(const BodyRun& run, const StepArray<BodyState>& states) const;
    void sumByIsland();
    float shrinkIslandImpulses(size_t firstRun, StepArray<BodyState>& states) const;

    const Islands& m_islands;
    StepArray<BodyEnergy> m_energies;       // по телам
    StepArray<Velocities> m_freeVelocities; // по телам: силы уже есть, касаний ещё нет
    StepArray<BodyRun> m_runs;
    StepArray<EnergySums> m_runSums;    // по отрезкам
    StepArray<EnergySums> m_islandSums; // по корням островов
    StepArray<float> m_impulseFraction; // по корням островов
};

} // namespace kp
