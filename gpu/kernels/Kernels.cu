// Ядра видеокарты. Собирается clang в PTX без CUDA SDK (gpu/CMakeLists.txt): формулы берутся из тех же
// заголовков, что у CPU, — #pragma делает их функциями и хоста, и карты. Слияния умножения со сложением
// нет (-ffp-contract=off, в PTX команды .rn, которые ptxas не сливает), деление и корень округляются
// правильно (div.rn.f64, sqrt.rn.f64), поэтому ответ ядра обязан совпасть с CPU бит в бит.

#define __host__ __attribute__((host))
#define __device__ __attribute__((device))
#define __global__ __attribute__((global))

// Стандартная библиотека — до #pragma: внутри неё заголовки libc++ стали бы функциями карты и переопределили бы new.
#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <limits>

#include <__clang_cuda_builtin_vars.h>

#pragma clang force_cuda_host_device begin
#include <collision/broadphase/ReachBounds.h>
#include <collision/narrowphase/GjkCore.h>
#include <collision/shapes/Support.h>
#include <dynamics/time_stepping/StepKinematics.h>
#pragma clang force_cuda_host_device end

namespace {

__device__ int threadNumber() { return int(blockIdx.x * blockDim.x + threadIdx.x); }

} // namespace

// Подшаг быстрого шага для всех тел: step_motion::advanceBody — та же функция, что у SoftStep.
extern "C" __global__ void advanceBodies(kp::MotionState* bodies, kp::SolverBody* states, const kp::step_motion::Pose* origin, int count, kp::Real h) {
    const int i = threadNumber();
    if (i < count) kp::step_motion::advanceBody(bodies[i], states[i], origin[i], h);
}

// Бруски досягаемости всех тел: reachBoundsOf и supportOf — те же функции, что у PairFinder и классов форм.
extern "C" __global__ void reachBounds(const kp::MotionState* bodies, const int* shapeOf, const kp::ShapeData* shapes, const kp::Vector3* vertices,
                                       const kp::Real* fastest, int count, kp::Vector3 gravity, kp::Real h, kp::Real contactDistance, kp::Real slack,
                                       kp::Bounds* out) {
    const int i = threadNumber();
    if (i >= count || shapeOf[i] < 0) return;
    const kp::ShapeData& shape = shapes[shapeOf[i]];
    const auto support = [&](kp::Vector3 d) { return kp::supportOf(shape, vertices, d); };
    out[i] = kp::reachBoundsOf(bodies[i].position, bodies[i].orientation, shape.radius, support, fastest[i], gravity, h, contactDistance, slack);
}

// Ближайшие точки пар тел (pairs — по два номера на пару): closestPointsOf — тот же GJK, что у closestPoints на CPU.
extern "C" __global__ void closestPairs(const int* pairs, int count, const kp::MotionState* bodies, const int* shapeOf, const kp::ShapeData* shapes,
                                        const kp::Vector3* vertices, const kp::Real* farther, kp::ClosestPoints* out) {
    const int k = threadNumber();
    if (k >= count) return;
    const int i = pairs[2 * k], j = pairs[2 * k + 1];
    const kp::Transform poseA{bodies[i].position, bodies[i].orientation}, poseB{bodies[j].position, bodies[j].orientation};
    out[k] = kp::closestPointsOf(shapes[shapeOf[i]], vertices, poseA, shapes[shapeOf[j]], vertices, poseB, farther[k]);
}

// Раскладка структур на карте: размеры сверяются с CPU перед копированием байт в байт.
extern "C" __global__ void layout(int* sizes) {
    sizes[0] = int(sizeof(kp::MotionState)), sizes[1] = int(sizeof(kp::SolverBody)), sizes[2] = int(sizeof(kp::step_motion::Pose));
    sizes[3] = int(sizeof(kp::ShapeData)), sizes[4] = int(sizeof(kp::Bounds)), sizes[5] = int(sizeof(kp::ClosestPoints));
}

// Пустое ядро: цена одного запуска.
extern "C" __global__ void empty() {}

// Пропускная способность арифметики: восемь независимых цепочек x ← x·a + b на нить, умножение и сложение —
// отдельные команды, как в движке. Операций на нить: rounds · 8 · 2.
template <class T> __device__ void multiplyAdd(T* out, int rounds, T a, T b) {
    T x[8];
    for (int k = 0; k < 8; ++k) x[k] = T(threadNumber() + k);
    for (int r = 0; r < rounds; ++r)
        for (int k = 0; k < 8; ++k) x[k] = x[k] * a + b;
    T sum = 0;
    for (int k = 0; k < 8; ++k) sum += x[k];
    out[threadNumber()] = sum;
}
extern "C" __global__ void multiplyAdd64(double* out, int rounds, double a, double b) { multiplyAdd(out, rounds, a, b); }
extern "C" __global__ void multiplyAdd32(float* out, int rounds, float a, float b) { multiplyAdd(out, rounds, a, b); }
