#pragma once
// Касания энергии не прибавляют. Проходы решают их приближённо: после удара тёплый старт подбрасывает столбик целиком — его движения как
// одного тела проходы не видят. Полная энергия острова, движения и в поле сил, за подшаг выросла — все импульсы его касаний умножаются на
// одну долю, наибольшую, с которой она прежняя (proofs/lean, share_keeps_energy): общий импульс не теряется, трение остаётся в конусе. Точный
// ответ проверку проходит всегда: с ним энергия убывает на ½ |δ + p|², где δ и p — прибавки скоростей от сил и от касаний. Сверять можно
// только ту скорость, с которой тела сдвинутся: работа сил — на этом сдвиге. Так держат устойчивость силовой отдачи в робототехнике (passivity
// observer: Hannaford, Ryu 2002). Острова с сочленениями и с движущейся опорой не сверяются: там энергию вправе прибавить привод.

#include "ContactConstraint.h"
#include "../graph/Islands.h"
#include "../threads/ColorPass.h"

namespace kp::boxstep {

class EnergyGuard {
public:
    EnergyGuard(const PairList& list, const std::vector<Body>& bodies, const JointSet& joints, const Islands& islands);
    void remember(const StepArray<BodyState>& states, size_t begin, size_t end); // скорости тел [begin, end): силы уже есть, касаний ещё нет
    // После касаний подшага, до сдвига тел: true — у каких-то островов импульсы уменьшены, во сколько раз — share.
    bool settle(StepArray<BodyState>& states, const ColorPass& round);
    float share(const ContactEdge& edge) const { return m_share[size_t(m_islands.of(edge))]; }

private:
    struct alignas(64) Mover { // строка кэша: проверка обходит все тела каждый подшаг
        float mass = 0, before = 0; // before — удвоенная энергия движения до сил, Дж
        F3 inertia;                 // главные моменты, кг·м²
        Rotation<float> pose;       // оси тела в начале кадра: по ним же решатель взял инерцию
        F3 dv, dw;                  // прибавка от сил за подшаг
        float product(F3 a, F3 turnA, F3 b, F3 turnB) const; // двух движений, в норме энергии
    };
    struct Motion { F3 v, w; };
    struct Run { int home, begin, end; }; // тела подряд — одного острова
    struct Sums {
        double grown = 0, before = 0; // Дж, вдвое
    };
    Sums weigh(const Run& run, const StepArray<BodyState>& states) const;
    float lessen(size_t first, StepArray<BodyState>& states) const;

    const Islands& m_islands;
    StepArray<Mover> m_movers; // по телам
    StepArray<Motion> m_free;  // по телам: силы уже есть, касаний ещё нет
    StepArray<Run> m_runs;
    StepArray<Sums> m_parts, m_whole; // по отрезкам и по корням островов
    StepArray<float> m_share;         // по корням островов
};

} // namespace kp::boxstep
