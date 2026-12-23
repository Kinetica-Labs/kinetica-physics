#pragma once
// Касание в решателе M: данные площадки для поштучного и пачечного решателя, список касаний кадра, настройки подшага.

#include "../body/BodyState.h"
#include <dynamics/box_step/Contact.h>
#include <dynamics/box_step/ContactGraph.h>
#include <dynamics/box_step/ContactSchedule.h>
#include <dynamics/box_step/ShapePairs.h>
#include <dynamics/time_stepping/SoftJoint.h>

#include <array>
#include <limits>

namespace kp::boxstep {

template<class T> struct Point : PointInput<T> {
    T mass{}, lever{}; // масса точки вдоль нормали, кг; плечо кручения, м
};
template<class T> struct Patch {
    Vec<T> normal, t1, t2;
    Symmetric<T> inverseInertiaA, inverseInertiaB;  // в осях мира, 1/(кг·м²)
    T invMassA{}, invMassB{};                       // 1/кг
    T friction{}, restitution{};
    Vec<T> centerA,centerB;
    T tanXX{},tanXY{},tanYY{}, twistMass{};
    Symmetric<T> rollingMass;                       // обратная к сумме обратных инерций; только при сопротивлении качению
    std::array<Point<T>,4> points{};
};
template<class T> struct WarmLoad {
    std::array<T,4> normal{};
    T tangent1{}, tangent2{}, twist{};
    Vec<T> rolling;
    void scale(T share)
    {
        for (T& impulse : normal) impulse *= share;
        tangent1 *= share, tangent2 *= share, twist *= share, rolling = share * rolling;
    }
};
template<class T> struct Load : WarmLoad<T> {
    std::array<T,4> total{}, bounced{};
};
struct ScalarContactConstraint {
    Patch<float> patch;
    Load<float> load;
    int a{}, b{}, count{}, contact{};
};

struct Step {
    float h, invH, pushSpeed, bounceSpeed, rolling, jointHz, jointDamping;
    int relaxIterations, impactSweeps;
};
enum class Pass { warm, push, relax, bounce };
constexpr Real kRestDepth = Real(1e-4); // м: глубже — тела раздвигаются сдвигом поз

class SolverTask;
struct PairList {
    ContactArray& contacts;                // все касания кадра
    EdgeArray& edges;                      // их рёбра; решаются те, у которых solved()
    const StepArray<BodySolverData>& data; // свойства тел в начале кадра
    SolverTask* task = nullptr;
    StepArray<ScalarContactConstraint> scalar;
    bool bounce = false, sameTopology = true;
};
// Кто решает касание: остров целиком — точно (planCones), столбик — точно среди проходов (planPillars), прочее — проходы. По касаниям: меньшее тело
// острова, нижнее тело столбика или −1; пусто — таких нет.
struct ContactPlan {
    StepArray<int> exact, stacked;
    bool passes(size_t c) const { return (exact.empty() || exact[c] < 0) && (stacked.empty() || stacked[c] < 0); }
};
// ContactSchedule.cpp: пачки касаний, которые решают проходы.
void updateSchedule(ContactSchedule& graph, PairList& list, const ShapePairSearch& geometry, const ContactPlan& plan);
// Supports.cpp: касания, где опора тяжёлого на лёгком — бесконечной массы, и проход по ним в скоростях.
StepArray<int> planSupports(const PairList& list, F3 up, float ratio);
void applySupports(const PairList& list, const StepArray<int>& supports, StepArray<BodyState>& states, F3 up);
// Impacts.cpp: удары упругих тел по очереди до подшагов; затем скорость сближения точек, от которой они отскочат.
void propagateImpacts(const PairList& list, StepArray<BodyState>& states, float dt, float threshold, int sweeps);
void armBounce(PairList& list, const StepArray<BodyState>& states);
// ScalarContactSolver.cpp: касание index — на место slot поштучного решателя; импульсы — обратно в касание.
void prepareScalar(PairList& list, const Step& step, int index, int slot);
void prepareAllScalar(PairList& list, const Step& step);
void storeScalar(PairList& list, const ScalarContactConstraint& constraint);
void scalarPass(ScalarContactConstraint& c, StepArray<BodyState>& states, const Step& step, Pass pass);
struct ColorPass;
class EnergyGuard;
struct WideSolver {
    virtual ~WideSolver() = default;
    virtual int wideContacts() const = 0;
    virtual void run(PairList&, StepArray<BodyState>&, const Step&, Pass, ColorPass&) = 0;
    virtual void move(StepArray<BodyState>&,const StepArray<BodySolverData>&,float h,float maxSpin,ColorPass&) = 0;
    virtual void lessen(const PairList&, const EnergyGuard&) = 0; // импульсы пачек — на долю их острова
    virtual void finish(PairList&) = 0; // импульсы — в касания
};
#ifdef KP_BOX_W8
std::unique_ptr<WideSolver> makeWide(PairList& list, const ContactSchedule& graph, const Step& step);
#endif
} // namespace kp::boxstep
