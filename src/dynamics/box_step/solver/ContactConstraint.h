#pragma once
// Касание в решателе M: ограничение на площадке, его данные для поштучного и пачечного решателя, настройки подшага.

#include "../body/BodyState.h"
#include "../lanes/RawArray.h"
#include <dynamics/box_step/BoxStep.h>
#include <dynamics/time_stepping/SoftJoint.h>

#include <array>
#include <limits>

namespace kp::boxstep {

template<class T> struct PointInput {
    Vec<T> a,b;
    T separation{}, approach{};
};
template<class T> struct Point : PointInput<T> {
    T mass{}, lever{};
    Vec<T> responseA, responseB; // I⁻¹(r × n), рад/с на один Н·с, в осях начала кадра.
};
template<class T> struct PatchMaterial {
    Vec<T> normal, t1,t2;
    Symmetric<T> rollingMass;
    T friction{}, rolling{}, restitution{};
    T bias{}, massScale{}, impulseScale{};
    T firm{}, firmBias{}; // глубже firm (м) касание жёсткое с поправкой firmBias (1/с)
};
template<class T> struct Patch : PatchMaterial<T> {
    Symmetric<T> inverseInertiaA, inverseInertiaB;  // в осях мира, 1/(кг·м²)
    T invMassA{}, invMassB{};                       // 1/кг
    Vec<T> centerA,centerB;
    T tanXX{},tanXY{},tanYY{}, twistMass{};
    std::array<Point<T>,4> points{};
};
template<class T> struct WarmLoad {
    std::array<T,4> normal{};
    T tangent1{}, tangent2{}, twist{};
    Vec<T> rolling;
};
template<class T> struct Load : WarmLoad<T> {
    std::array<T,4> total{}, bounced{};
};
struct ScalarContactConstraint {
    Patch<float> patch;
    Load<float> load;
    int a{}, b{}, count{};
};

// Плечи в метрах принадлежат слоту площадки. При переносе меняется только зазор текущего кадра.
struct ContactConstraint {
    PatchMaterial<float> patch;
    WarmLoad<float> load;
    const ManifoldAnchors* anchors{};
    const std::array<Real,4>* gaps{};
    std::array<float,4> approach{};
    Rotation<float> turnA{{},1}, turnB{{},1}; // поворот тел с опорной позы площадки: плечи идут за телами
    int a{}, b{}, count{}, memorySlot{}, scalar{-1};
    bool turned{};

    F3 armA(int i) const { return turned ? turnA.rotate(narrow(anchors->a[i])) : narrow(anchors->a[i]); }
    F3 armB(int i) const { return turned ? turnB.rotate(narrow(anchors->b[i])) : narrow(anchors->b[i]); }
    PointInput<float> point(int i) const {
        if (i >= count) return {};
        return {armA(i), armB(i),
                gaps ? float((*gaps)[i]) : anchors->gap[i], approach[i]};
    }
};
struct Step {
    float h, invH, pushSpeed, bounceSpeed, rolling, contactHz, damping, jointHz, jointDamping, anchorTurn;
    int relaxIterations, impactSweeps;
};
enum class Pass { warm, push, relax, bounce };

class SolverTask;
struct PairList {
    SolverTask* task=nullptr;
    RawArray<ContactConstraint> contacts;
    StepArray<ScalarContactConstraint> scalar;
    const BodySolverData* bodies{}; // Свойства тел начала кадра, общие для всех площадок.
    bool bounce = false, sameTopology = true;
};
void prepare(PairList& out, const std::vector<ContactPair>& pairs, const std::vector<Body>& bodies,
             const StepArray<BodySolverData>& data, const StepArray<BodyState>& states, std::vector<ContactMemory>& memories, std::vector<ContactMemory>& next,
             const Step& step, const RecycledContactGaps& gaps, float warmScale);
void updateSchedule(ContactSchedule& graph, const PairList& list, const StepArray<BodySolverData>& bodies, std::vector<ContactMemory>& memories,
                    bool islands = false);
void store(const PairList& pairs, std::vector<ContactMemory>& memories);
// Supports.cpp: касания, где опора тяжёлого на лёгком — бесконечной массы, и проход по ним в скоростях.
StepArray<int> planSupports(const PairList& list, const StepArray<BodySolverData>& data, F3 up, float ratio);
void applySupports(const PairList& list, const StepArray<int>& supports, StepArray<BodyState>& states,
                   const StepArray<BodySolverData>& data, F3 up);
void propagateImpacts(PairList& list, StepArray<BodyState>& states, const StepArray<BodySolverData>& data, float dt,
                      float threshold, int sweeps);
BodySolverData properties(const Body& b, Vector3 gravity, float h);
void integrateVelocity(BodyState& state, const BodySolverData& data, const Body& body, float h);
void integratePosition(BodyState& state, float h, float maxSpin);
void restrictMotion(BodyState& state, float fraction, F3 gravityDt);
void publish(Body& body, const BodyState& state);
void prepareScalar(PairList& list, int index, int slot);
void prepareAllScalar(PairList& list);
void scalarPass(ScalarContactConstraint& c, StepArray<BodyState>& states, const Step& step, Pass pass);
struct ColorPass;
struct WideSolver {
    virtual ~WideSolver() = default;
    virtual int wideContacts() const = 0;
    virtual void run(PairList&, StepArray<BodyState>&, const Step&, Pass, ColorPass&) = 0;
    // Пачки [begin, end) по порядку, одним потоком: проход одного острова.
    virtual void solveRange(PairList&, StepArray<BodyState>&, const Step&, Pass, std::size_t begin, std::size_t end) = 0;
    virtual void move(StepArray<BodyState>&,const StepArray<BodySolverData>&,float h,float maxSpin,ColorPass&) = 0;
    virtual void finish(PairList&) = 0;
};
#ifdef KP_BOX_W8
std::unique_ptr<WideSolver> makeWide(PairList& list, const ContactSchedule& graph);
#endif
} // namespace kp::boxstep
