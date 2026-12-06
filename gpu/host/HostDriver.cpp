// Процессор на месте драйвера CUDA (KP_DEVICE=cpu) — опытный путь: массовый режим без видеокарты. Память карты — куча, модуль
// ядер — библиотека kinetica-kernels-host (те же gpu/kernels, собранные для процессора), запуск ядра — блоки по потокам пула
// (KP_THREADS). Хэш мягкого режима — как у карты бит в бит; замеры — docs/reports/cpu-mass-mode-2026-12-06.md.

#include "../CudaDriver.h"

#include <math/WorkerPool.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#else
#include <dlfcn.h>
#endif

namespace kp::gpu {
namespace {

struct HostEntry {
    const char* name;
    void (*run)(void** arguments, unsigned first, unsigned last, unsigned threads, unsigned lanes);
    int blockwise;
};

const HostEntry* table = nullptr;
int tableSize = 0;
constexpr unsigned kWorthThreads = 4096; // запуск меньше стольких нитей идёт в вызывающем потоке: будить пул дороже

void* exported(const char* name) {
#ifdef _WIN32
    static const HMODULE library = LoadLibraryA("libkinetica-kernels-host.dll");
    void* found = library ? reinterpret_cast<void*>(GetProcAddress(library, name)) : nullptr;
#else
    static void* library = dlopen("libkinetica-kernels-host.so", RTLD_NOW | RTLD_LOCAL);
    void* found = library ? dlsym(library, name) : nullptr;
#endif
    if (!found) throw std::runtime_error(std::string("библиотека ядер процессора: нет ") + name);
    return found;
}

// Замер по ядрам (KP_HOST_PROFILE=1): время, число запусков и нитей каждого ядра — печать при выходе.
struct KernelCost {
    double ms = 0;
    long long launches = 0, lanes = 0;
};
struct Profile {
    std::vector<KernelCost> costs;
    ~Profile() {
        if (!std::getenv("KP_HOST_PROFILE")) return;
        for (size_t k = 0; k < costs.size(); ++k)
            if (costs[k].launches > 0) std::printf("ядро %-22s %10.1f мс  запусков %8lld  нитей %12lld\n", table[k].name, costs[k].ms, costs[k].launches, costs[k].lanes);
    }
} profile;

Result loadModule(Module* module, const void*, unsigned, int*, void**) {
    table = static_cast<const HostEntry*>(reinterpret_cast<const void* (*)(int*)>(exported("kpHostKernels"))(&tableSize));
    profile.costs.assign(size_t(tableSize), {});
    *module = nullptr;
    return 0;
}

Result findFunction(Function* function, Module, const char* name) {
    for (int k = 0; k < tableSize; ++k)
        if (std::strcmp(table[k].name, name) == 0) return *function = reinterpret_cast<Function>(const_cast<HostEntry*>(&table[k])), 0;
    return 500; // CUDA_ERROR_NOT_FOUND
}

// Блоки ядра — потокам пула, подряд идущими долями: ядро пишет каждой нитью в своё место, поэтому ответ от числа потоков не
// зависит. Блок с барьерами считает одна нить — это весь остров за кадр, поэтому он раздаётся потокам при любом числе блоков.
Result launch(Function function, unsigned blocks, unsigned, unsigned, unsigned threads, unsigned, unsigned, unsigned, Stream, void** arguments, void**) {
    const HostEntry& entry = *reinterpret_cast<const HostEntry*>(function);
    const unsigned lanes = entry.blockwise ? 1 : threads;
    const bool worth = entry.blockwise ? blocks > 1 : blocks * lanes >= kWorthThreads;
    const size_t chunks = worth ? std::min<size_t>(blocks, size_t(WorkerPool::shared().threads()) * 4) : 1;
    const auto from = std::chrono::steady_clock::now();
    WorkerPool::shared().run(chunks, [&](size_t k) { entry.run(arguments, unsigned(blocks * k / chunks), unsigned(blocks * (k + 1) / chunks), threads, lanes); });
    KernelCost& cost = profile.costs[size_t(&entry - table)];
    cost.ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - from).count();
    ++cost.launches, cost.lanes += static_cast<long long>(blocks) * lanes;
    return 0;
}

} // namespace

CudaDriver hostDriver() {
    CudaDriver d{};
    if (const char* threads = std::getenv("KP_THREADS")) WorkerPool::shared().resize(std::atoi(threads));
    d.init = [](unsigned) -> Result { return 0; };
    d.deviceGet = [](DeviceHandle* device, int) -> Result { return *device = 0, 0; };
    d.deviceGetName = [](char* name, int length, DeviceHandle) -> Result { return std::strncpy(name, "процессор", size_t(length) - 1), 0; };
    d.deviceGetAttribute = [](int* value, int, DeviceHandle) -> Result { return *value = WorkerPool::shared().threads(), 0; };
    d.ctxCreate = [](Context* context, unsigned, DeviceHandle) -> Result { return *context = nullptr, 0; };
    d.ctxDestroy = [](Context) -> Result { return 0; };
    d.ctxSynchronize = []() -> Result { return 0; };
    d.moduleLoadDataEx = loadModule;
    d.moduleUnload = [](Module) -> Result { return 0; };
    d.moduleGetFunction = findFunction;
    d.memAlloc = [](Address* address, std::size_t bytes) -> Result { return *address = Address(reinterpret_cast<std::uintptr_t>(std::calloc(1, bytes ? bytes : 1))), 0; };
    d.memFree = [](Address address) -> Result { return std::free(reinterpret_cast<void*>(std::uintptr_t(address))), 0; };
    d.memcpyHtoD = [](Address target, const void* source, std::size_t bytes) -> Result { return std::memcpy(reinterpret_cast<void*>(std::uintptr_t(target)), source, bytes), 0; };
    d.memcpyDtoH = [](void* target, Address source, std::size_t bytes) -> Result { return std::memcpy(target, reinterpret_cast<const void*>(std::uintptr_t(source)), bytes), 0; };
    d.launchKernel = launch;
    d.getErrorName = [](Result, const char** name) -> Result { return *name = "ошибка процессорных ядер", 0; };
    d.funcGetAttribute = [](int* value, int, Function) -> Result { return *value = 0, 0; };
    return d;
}

} // namespace kp::gpu
