#pragma once
#include <dynamics/box_step/BoxStep.h>
#include <dynamics/time_stepping/SoftJoint.h>
#include "RawArray.h"
#include <array>
#include <limits>
#include <type_traits>

namespace kp::boxstep {

template<class T> struct Vec {
    T x{}, y{}, z{};
    T dot(Vec b) const { return x*b.x + y*b.y + z*b.z; }
    Vec cross(Vec b) const { return {y*b.z-z*b.y, z*b.x-x*b.z, x*b.y-y*b.x}; }
};
template<class T> inline Vec<T> operator+(Vec<T> a, Vec<T> b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
template<class T> inline Vec<T> operator-(Vec<T> a, Vec<T> b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
template<class T> inline Vec<T> operator*(T s, Vec<T> a) { return {s*a.x, s*a.y, s*a.z}; }

template<class T> struct Symmetric {
    T xx{}, xy{}, xz{}, yy{}, yz{}, zz{};
    Vec<T> apply(Vec<T> v) const {
        return {xx*v.x+xy*v.y+xz*v.z, xy*v.x+yy*v.y+yz*v.z, xz*v.x+yz*v.y+zz*v.z};
    }
};
template<class T> struct Rotation {
    Vec<T> v{};
    T w{};
    Vec<T> inverse(Vec<T> u) const {
        const auto t = v.cross(u);
        const auto d = v.cross(t) - w*t;
        return u + (d+d);
    }
    Vec<T> rotate(Vec<T> u) const { return Rotation<T>{{-v.x,-v.y,-v.z},w}.inverse(u); }
};
template<class T> inline Vec<T> operator*(Vec<T> v, float s) { return {v.x*s, v.y*s, v.z*s}; }
// Тело в подшаге, как b3BodyState у Box3D: скорости v (м/с) и w (рад/с) и сдвиг от позы начала кадра — он меньше
// самой позы, и округление вдали от начала координат не растёт. Две загрузки AVX2: всё в одной строке кеша 64 байта.
template<class T> struct alignas(std::is_same_v<T,float> ? 64 : alignof(T)) State {
    Vec<T> v;
    T padV{};
    Vec<T> w;
    T padW{};
    Vec<T> deltaPosition;
    T padP{};
    Rotation<T> deltaRotation;
};

using F3 = Vec<float>;
using BodyState = State<float>;
inline F3 narrow(Vector3 v) { return {float(v.x), float(v.y), float(v.z)}; }
inline Rotation<float> narrow(Quaternion q) { return {{float(q.x), float(q.y), float(q.z)}, float(q.w)}; }
inline Vector3 real(F3 v) { return {v.x, v.y, v.z}; }
inline float reciprocal(float x) { return x > 0 ? 1.0f/x : 0.0f; }
inline float length(F3 v) { return rootOf(v.dot(v)); }
inline F3 unit(F3 v) { return reciprocal(length(v))*v; }

struct BodySolverData {
    Symmetric<float> inertia;
    float invMass{}, dampV{};
    F3 dv, dw, principal;
    float dampW{};
    bool dynamic{}, moving{}, gyro{}, island{}; // island — тело решает задание острова, а не общий подшаг
};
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
};
template<class T> struct Patch : PatchMaterial<T> {
    Symmetric<T> ia,ib;
    T ma{},mb{};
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
    const BoxAnchorFrame* anchors{};
    const std::array<Real,4>* gaps{};
    std::array<float,4> approach{};
    Rotation<float> turnA{{},1}, turnB{{},1}; // поворот тел с опорной позы площадки: плечи идут за телами
    int a{}, b{}, count{}, cache{}, scalar{-1};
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
             const StepArray<BodySolverData>& data, const StepArray<BodyState>& states, std::vector<BoxContactMemory>& cache, std::vector<BoxContactMemory>& next,
             const Step& step, const BoxContactGaps& gaps, float warmScale);
void updateSchedule(ContactSchedule& graph, const PairList& list, const StepArray<BodySolverData>& bodies, std::vector<BoxContactMemory>& cache,
                    bool islands = false);
void store(const PairList& pairs, std::vector<BoxContactMemory>& cache);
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
