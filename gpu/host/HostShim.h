#pragma once
// Ядра массового режима на процессоре: то, что у карты даёт компилятор CUDA. Номер нити и блока — переменные потока; барьер
// блока пуст — блок считает одна нить процессора (лент не 32, а одна: kLanes в CubeIslandSolver.cu);
// ядра, у которых блок целиком считает одна нить, берут его отрезок blockRange.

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

// У процессора блок считает одна нить по очереди, поэтому счёт по общим счётчикам первая нить блока копит у себя и прибавляет
// разом: у летящей кучи остров один, и атомарное сложение каждой пары в один счётчик с 12 потоков шло дольше, чем с одного (строка
// кэша переходит между ядрами). Отрезок блока — [first, last) из count; ядра так считает одна нить блока (blockwise в HostKernels.cpp).
__device__ bool blockRange(int count, int& first, int& last) {
    first = int(blockIdx.x * blockDim.x), last = first + int(blockDim.x) < count ? first + int(blockDim.x) : count;
    return threadIdx.x == 0 && first < last;
}

// Подряд идущие прибавки к одному счётчику — одной: add(key, 1) копит, flush() отдаёт остаток.
struct RunSum {
    int* counters;
    int key = -1, run = 0;
    void add(int at, int amount) {
        if (at != key) flush(), key = at;
        run += amount;
    }
    void flush() {
        if (run != 0) __atomic_fetch_add(&counters[key], run, __ATOMIC_RELAXED);
        run = 0;
    }
};
} // namespace
