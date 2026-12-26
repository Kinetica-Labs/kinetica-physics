#pragma once
// Кадр, как его видит кусок острова: касания, тела и длина подшага. У островов подшаг в substepRatio раз длиннее
// подшага кадра: опора и трение решаются точно, и частые толчки им не нужны. У столбиков, которые идут вместе с
// проходами, substepRatio равно единице.

#include "dynamics/linkage/PointLockRow.hpp"
#include "dynamics/sequential_impulse/ContactList.hpp"
#include "dynamics/sequential_impulse/SubstepSettings.hpp"

#include <vector>

namespace kp {

struct ConeFrame {
    ContactList& list;
    const std::vector<Body>& bodies;
    StepArray<BodyState>& states;
    const SubstepSettings& step;
    float maxSpin;     // рад/с
    int substeps;      // подшагов острова за кадр
    Real substepRatio; // во сколько раз подшаг острова длиннее подшага кадра
    Real h;            // с: подшаг острова
    // Сочленения мира и их строки в кадре: нужны островам, у столбиков сочленений нет.
    const JointSet* joints = nullptr;
    StepArray<PointLockRow>* jointRows = nullptr;

    Real duration() const { return h * substeps; } // с: длительность кадра

    // Этапы кадра, на которых сдвиги тел сверяются с точками вне задачи: каждый подшаг, затем раздвигание
    // глубины и взгляд на подшаг дальше кадра.
    size_t pushOutStage() const { return size_t(substeps); }
    size_t lookAheadStage() const { return size_t(substeps) + 1; }
    size_t stageCount() const { return size_t(substeps) + 2; }
};

} // namespace kp
