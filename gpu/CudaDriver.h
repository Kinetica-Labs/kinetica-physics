#pragma once
// Драйвер CUDA, загруженный во время работы (nvcuda.dll, libcuda.so.1): сборке не нужен CUDA SDK, а машина
// без драйвера узнаёт об этом при запуске. Объявлены только нужные функции API драйвера; их сигнатуры
// стабильны с CUDA 4 (суффикс _v2 — 64-битные адреса). Ядра собираются clang в PTX (gpu/CMakeLists.txt),
// драйвер переводит PTX в код карты при загрузке модуля.

#include <cstddef>
#include <cstdint>

namespace kp::gpu {

using Result = int;        // CUresult: 0 — успех
using DeviceHandle = int;  // CUdevice
using Address = std::uint64_t; // CUdeviceptr — адрес в памяти карты
using Context = struct CudaContext*;
using Module = struct CudaModule*;
using Function = struct CudaFunction*;
using Stream = struct CudaStream*;

struct CudaDriver {
    Result (*init)(unsigned flags);
    Result (*deviceGet)(DeviceHandle* device, int ordinal);
    Result (*deviceGetName)(char* name, int length, DeviceHandle device);
    Result (*deviceGetAttribute)(int* value, int attribute, DeviceHandle device);
    Result (*ctxCreate)(Context* context, unsigned flags, DeviceHandle device);
    Result (*ctxDestroy)(Context context);
    Result (*ctxSynchronize)();
    Result (*moduleLoadDataEx)(Module* module, const void* image, unsigned count, int* options, void** values);
    Result (*moduleUnload)(Module module);
    Result (*moduleGetFunction)(Function* function, Module module, const char* name);
    Result (*memAlloc)(Address* address, std::size_t bytes);
    Result (*memFree)(Address address);
    Result (*memcpyHtoD)(Address target, const void* source, std::size_t bytes);
    Result (*memcpyDtoH)(void* target, Address source, std::size_t bytes);
    Result (*memcpyDtoD)(Address target, Address source, std::size_t bytes);
    Result (*launchKernel)(Function function, unsigned gridX, unsigned gridY, unsigned gridZ, unsigned blockX, unsigned blockY,
                           unsigned blockZ, unsigned sharedBytes, Stream stream, void** arguments, void** extra);
    Result (*getErrorName)(Result result, const char** name);
    Result (*funcGetAttribute)(int* value, int attribute, Function function);

    // Драйвер, загруженный один раз на процесс; без драйвера — исключение с причиной.
    static const CudaDriver& shared();
    // Процессор на месте драйвера при любой сборке (host/HostDriver.cpp): те же ядра во float, ответ бит в бит как у карты.
    static const CudaDriver& host();
    // Отказ драйвера — исключение с именем ошибки и вызовом, который её вернул.
    void check(Result result, const char* call) const;
};

} // namespace kp::gpu
