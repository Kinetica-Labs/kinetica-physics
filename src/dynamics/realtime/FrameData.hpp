#pragma once
// Данные одного кадра: тела, их состояния, касания и настройки подшага.
//
// Состояние тела (BodyState) — скорости и сдвиг от позы начала кадра — меняет каждый подшаг. Его свойства
// (BodySolverData) — масса, инерция, прибавка скорости от сил за подшаг — весь кадр одни и те же.
// Сами тела (Body) читаются в начале кадра и записываются в конце (FrameEnd).

#include "dynamics/sequential_impulse/ContactList.hpp"
#include "dynamics/sequential_impulse/SubstepSettings.hpp"
#include "threads/FrameScheduler.hpp"
#include "collision/ContactSearch.hpp"
#include "dynamics/StepSettings.hpp"
#include "dynamics/StepStage.hpp"

namespace kp {

class Islands;
class RestingIslands;

struct FrameData {
    FrameData(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt, const StepSettings& settings,
              const StageObserver& observer, ContactSearch::FrameContacts& found);

    // Скорости тел в начале кадра; сдвигов ещё нет.
    void readVelocities(StageRunner runner);
    // Масса, инерция и прибавки от сил. Тело стоящего острова для решателя — неподвижная опора.
    void setBodyData(const Islands& islands, const RestingIslands& resting, StageRunner runner);

    // Отмечает тела островов, где касания давят или сомкнутся за кадр.
    void markTouchingIslands(const Islands& islands);

    std::vector<Body>& bodies;
    const JointSet& joints;
    const StepSettings& settings;
    const StageObserver& observer;
    Vector3 gravity; // м/с²
    Float3 up{};     // навстречу тяжести, длины 1; без тяжести — ноль
    Real dt;         // с

    int substeps;
    float maxSpin;        // рад/с: за кадр тело поворачивается не больше чем на π/4
    SubstepSettings step; // настройки одного подшага

    StepArray<BodyState> states;
    StepArray<BodySolverData> bodyData;
    ContactList contacts;
};

} // namespace kp
