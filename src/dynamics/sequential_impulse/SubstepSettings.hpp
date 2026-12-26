#pragma once
// Настройки одного подшага и виды прохода. Проход — один обход всех касаний (у сочленений — всех связей) с
// одной задачей: тёплый старт, нормали, расслабление или отскок. Настройки читают проходы по касаниям
// (sequential_impulse/), сочленения и точный решатель островов (cone_solver/).

#include "math/math_functions.hpp"

#include <type_traits>

namespace kp {

struct SubstepSettings {
    float h;                 // длина подшага, с
    float inverseH;          // 1 / h, 1/с
    float pushSpeed;         // м/с: быстрее этого проникновение не убирается
    float bounceSpeed;       // м/с: при более медленном сближении тела не отскакивают
    float rollingResistance; // м: плечо сопротивления качению; ноль — без него
    float jointHz;           // Гц: жёсткость связей сочленений
    float jointDamping;      // доля критического затухания
    int relaxIterations;     // проходов Relax за подшаг
    int impactSweeps;        // ударов за кадр на каждую упругую пару тел, не больше (impacts/ImpactSequence.hpp)
};

enum class SolverPass {
    WarmStart, // импульсы прошлого подшага сразу прикладываются к скоростям тел
    PushOut,   // нормали, затем сдвиг поз тех точек, что вошли глубже kRestDepth
    Relax      // нормали ещё раз, затем качение, кручение и трение
};

constexpr Real kRestDepth = Real(1e-4); // м: тела, вошедшие друг в друга глубже, раздвигаются сдвигом поз

// Превращает проход, известный только во время работы, в постоянную шаблона: ядро каждого прохода собирается
// отдельно и ветвлений внутри не имеет. act получает std::integral_constant<SolverPass, …>.
template<class Act> void withPass(SolverPass pass, const Act& act) {
    switch (pass) {
    case SolverPass::WarmStart:
        act(std::integral_constant<SolverPass, SolverPass::WarmStart>{});
        break;
    case SolverPass::PushOut:
        act(std::integral_constant<SolverPass, SolverPass::PushOut>{});
        break;
    case SolverPass::Relax:
        act(std::integral_constant<SolverPass, SolverPass::Relax>{});
        break;
    }
}

} // namespace kp
