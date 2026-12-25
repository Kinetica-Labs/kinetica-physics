#include "CudaDriver.h"

#include <cstdlib>
#include <stdexcept>
#include <string>

#ifdef _WIN32
#include <windows.h>
#else
#include <dlfcn.h>
#endif

extern const char kKernelsFloatPtx[];

namespace kp::gpu {
namespace {

void* openLibrary() {
#ifdef _WIN32
    return reinterpret_cast<void*>(LoadLibraryA("nvcuda.dll"));
#else
    return dlopen("libcuda.so.1", RTLD_NOW | RTLD_LOCAL);
#endif
}

void* symbol(void* library, const char* name) {
#ifdef _WIN32
    void* found = reinterpret_cast<void*>(GetProcAddress(static_cast<HMODULE>(library), name));
#else
    void* found = dlsym(library, name);
#endif
    if (!found) throw std::runtime_error(std::string("в драйвере CUDA нет функции ") + name);
    return found;
}

template <class Pointer> void bind(Pointer& target, void* library, const char* name) { target = reinterpret_cast<Pointer>(symbol(library, name)); }

CudaDriver loadDriver() {
    void* library = openLibrary();
    if (!library) throw std::runtime_error("драйвер CUDA не найден (nvcuda.dll / libcuda.so.1)");
    CudaDriver d{};
    bind(d.init, library, "cuInit"), bind(d.deviceGet, library, "cuDeviceGet");
    bind(d.deviceGetName, library, "cuDeviceGetName"), bind(d.deviceGetAttribute, library, "cuDeviceGetAttribute");
    bind(d.ctxCreate, library, "cuCtxCreate_v2"), bind(d.ctxDestroy, library, "cuCtxDestroy_v2");
    bind(d.ctxSynchronize, library, "cuCtxSynchronize"), bind(d.moduleLoadDataEx, library, "cuModuleLoadDataEx");
    bind(d.moduleUnload, library, "cuModuleUnload"), bind(d.moduleGetFunction, library, "cuModuleGetFunction");
    bind(d.memAlloc, library, "cuMemAlloc_v2"), bind(d.memFree, library, "cuMemFree_v2");
    bind(d.memcpyHtoD, library, "cuMemcpyHtoD_v2"), bind(d.memcpyDtoH, library, "cuMemcpyDtoH_v2");
    bind(d.memcpyDtoD, library, "cuMemcpyDtoD_v2");
    bind(d.launchKernel, library, "cuLaunchKernel"), bind(d.getErrorName, library, "cuGetErrorName");
    bind(d.funcGetAttribute, library, "cuFuncGetAttribute");
    d.check(d.init(0), "cuInit");
    return d;
}

} // namespace

CudaDriver hostDriver(); // host/HostDriver.cpp: процессор на месте драйвера

// Ядра исполняет процессор, если модулей карты в сборке нет (KP_GPU=OFF) или так велит ключ запуска KP_DEVICE=cpu.
const CudaDriver& CudaDriver::shared() {
    const char* device = std::getenv("KP_DEVICE");
    if (kKernelsFloatPtx[0] == '\0' || (device && std::string(device) == "cpu")) return host();
    static const CudaDriver driver = loadDriver();
    return driver;
}

const CudaDriver& CudaDriver::host() {
    static const CudaDriver driver = hostDriver();
    return driver;
}

void CudaDriver::check(Result result, const char* call) const {
    if (result == 0) return;
    const char* name = nullptr;
    if (getErrorName) getErrorName(result, &name);
    throw std::runtime_error(std::string(call) + ": " + (name ? name : "код " + std::to_string(result)));
}

} // namespace kp::gpu
