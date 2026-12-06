#pragma once
// Ядра массового режима на процессоре: то, что у карты даёт компилятор CUDA. Номер нити и блока — переменные потока; барьер
// блока пуст — блок считает одна нить процессора (лент не 32, а одна: kLanes в CubeKernels.cu).

#define __host__
#define __device__
#define __global__

namespace {
struct KernelIndex { unsigned x, y, z; };
thread_local KernelIndex threadIdx, blockIdx, blockDim;
inline void __nvvm_bar_sync(int) {}
} // namespace
