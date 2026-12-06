#pragma once
// Ядра массового режима на процессоре: то, что у карты даёт компилятор CUDA. Номер нити и блока — переменные потока; барьер
// блока пуст — блок считает одна нить процессора (лент не 32, а одна: kLanes в CubeKernels.cu).

#define __host__
#define __device__ inline
#define __global__

namespace {
struct KernelIndex { unsigned x, y, z; };
thread_local KernelIndex threadIdx, blockIdx, blockDim;
inline void __nvvm_bar_sync(int) {}

#ifndef __clang__
// У g++ встроенной функции «наибольшее атомарно» нет: то же сравнением с обменом.
template <class T, class V> T __atomic_fetch_max(T* target, V value, int) {
    T seen = __atomic_load_n(target, __ATOMIC_RELAXED);
    while (seen < T(value) && !__atomic_compare_exchange_n(target, &seen, T(value), true, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {}
    return seen;
}
#endif
} // namespace
