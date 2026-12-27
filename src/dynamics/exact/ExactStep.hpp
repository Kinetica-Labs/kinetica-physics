#pragma once
// Точный шаг. Делится на отрезки в моменты событий: удар решается тогда, когда он произошёл, и
// остаток шага продолжается с новыми скоростями — время не теряется. Цена шага не ограничена.

#include "memory/StepMemory.hpp"
#include "collision/ContactPair.hpp"
#include "joints/JointSet.hpp"
#include "ContactSolver.hpp"
#include "EventSearch.hpp"
#include "Rate.hpp"
#include "dynamics/StepReport.hpp"
#include "dynamics/StepStage.hpp"

#include <functional>
#include <utility>
#include <vector>

namespace kp {

class ExactStep {
public:
    // contactForces и stopped — память между шагами: силы в точках контакта с прошлого отрезка
    // (тёплый старт) и пара, остановкой скольжения которой он закончился.
    ExactStep(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, ContactForces& contactForces,
              ContactSolver::SlidingStop& stopped, StepReport& report)
        : m_bodies(bodies),
          m_joints(joints),
          m_gravity(gravity),
          m_contactForces(contactForces),
          m_stopped(stopped),
          m_report(report),
          m_events(bodies, joints) {}

    int maxSegments = 0; // наибольшее число отрезков; ноль — без предела
    std::function<void(StepStage)> observer;
    // Каждый удар: пары, импульсы в их точках и тела перед ударом.
    std::function<void(const std::vector<ContactPair>&, const ContactForces&, const std::vector<Body>&)> onStrike;

    void run(Real dt);

    std::vector<ContactPair> lastPairs; // пары последнего отрезка: к их точкам приложены contactForces

private:
    // Силы на отрезке и момент, когда на нём остановится скольжение какой-нибудь точки.
    struct Forces {
        StepArray<Rate> rates;
        ContactSolver::SlidingStop slidingStop;
        StepArray<Rate> bonds; // доля сочленений в rates
        bool resolved = true;  // связи сочленений в конце отрезка выполнены
        bool moving = false;   // тела движутся: зазоры опоры в конце отрезка надо мерить
    };
    enum class Cut { None, Impact, SlidingStop, Turn }; // чем оборван отрезок
    Real advance(Real h);
    // Части advance: укорачивание отрезка по пределу поворота тела в контакте и до ближайшего события.
    void limitTurn(const std::vector<ContactPair>& pairs, Real& time, Forces& forces, Cut& cut);
    void cutAtEvents(const std::vector<ContactPair>& pairs, Real h, Real& time, Forces& forces, Cut& cut,
                     ContactSolver::SlidingStop& stopped);
    // Воздух (Body::airDrag). Летящее тело — то, которого не держат ни касания, ни сочленения.
    void findFlying(const std::vector<ContactPair>& pairs);
    Vector3 pullOn(const Body& body) const { return m_gravity + body.mass.inverseMass * body.force; } // м/с²
    void move(const std::vector<ContactPair>& pairs, const Forces& forces, Real time);
    std::vector<ContactPair> contacts(Real h) const;
    void resolveImpacts(const std::vector<ContactPair>& touching);
    Forces forcesWithin(const std::vector<ContactPair>& pairs, Real& time);
    Forces computeForces(const std::vector<ContactPair>& pairs, Real h);
    bool forcesPass(const std::vector<ContactPair>& pairs, Real h, int pass, const std::vector<Body>& before,
                    const StepArray<Real>& bias, Forces& forces);
    void solveForces(ContactSolver& solver, Real h, const std::vector<Body>& before, Forces& forces);
    bool fitGaps(const std::vector<ContactPair>& pairs, Real& time, Forces& forces);
    Vector3 up() const;
    Real restBounceSpeed() const;
    void notify(StepStage stage) {
        if (observer) observer(stage);
    }

    std::vector<Body>& m_bodies;
    const JointSet& m_joints;
    Vector3 m_gravity;
    ContactForces& m_contactForces;
    ContactSolver::SlidingStop& m_stopped;
    StepReport& m_report;
    EventSearch m_events;
    StepArray<char> m_isFlying; // летит сквозь воздух
    Real m_shortestFit = 0; // с: отрезок короче ради измеренного зазора не дробится (fitGaps)
    // Пары, у которых в этом шаге уже была остановка скольжения (ContactSolver::slidingStop).
    StepArray<std::pair<int, int>> m_stoppedThisStep;
};

} // namespace kp
