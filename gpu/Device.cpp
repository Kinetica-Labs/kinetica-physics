#include "Device.h"

#include <stdexcept>

namespace kp::gpu {
namespace {

constexpr int kMultiprocessorCount = 16; // CU_DEVICE_ATTRIBUTE_MULTIPROCESSOR_COUNT
constexpr int kJitErrorLog = 5, kJitErrorLogSize = 6; // CU_JIT_ERROR_LOG_BUFFER, …_SIZE_BYTES

} // namespace

Device::Device(const char* ptx) : cuda_(CudaDriver::shared()) {
    cuda_.check(cuda_.deviceGet(&device_, 0), "cuDeviceGet");
    cuda_.check(cuda_.ctxCreate(&context_, 0, device_), "cuCtxCreate");
    char log[8192] = {};
    int options[] = {kJitErrorLog, kJitErrorLogSize};
    void* values[] = {log, reinterpret_cast<void*>(std::uintptr_t(sizeof(log)))};
    const Result loaded = cuda_.moduleLoadDataEx(&module_, ptx, 2, options, values);
    if (loaded != 0) {
        cuda_.ctxDestroy(context_);
        throw std::runtime_error(std::string("PTX не загружен: ") + log);
    }
}

Device::~Device() {
    if (module_) cuda_.moduleUnload(module_);
    if (context_) cuda_.ctxDestroy(context_);
}

std::string Device::name() const {
    char text[256] = {};
    cuda_.check(cuda_.deviceGetName(text, int(sizeof(text)), device_), "cuDeviceGetName");
    return text;
}

int Device::multiprocessors() const {
    int count = 0;
    cuda_.check(cuda_.deviceGetAttribute(&count, kMultiprocessorCount, device_), "cuDeviceGetAttribute");
    return count;
}

int Device::registers(Function kernel) const {
    int value = 0;
    cuda_.check(cuda_.funcGetAttribute(&value, 4, kernel), "cuFuncGetAttribute"); // CU_FUNC_ATTRIBUTE_NUM_REGS
    return value;
}

int Device::localBytes(Function kernel) const {
    int value = 0;
    cuda_.check(cuda_.funcGetAttribute(&value, 3, kernel), "cuFuncGetAttribute"); // CU_FUNC_ATTRIBUTE_LOCAL_SIZE_BYTES
    return value;
}

Function Device::function(const char* name) const {
    Function kernel = nullptr;
    cuda_.check(cuda_.moduleGetFunction(&kernel, module_, name), name);
    return kernel;
}

void Device::launch(Function kernel, int count, void** arguments, int threads) const {
    const unsigned blocks = unsigned((count + threads - 1) / threads);
    cuda_.check(cuda_.launchKernel(kernel, blocks > 0 ? blocks : 1, 1, 1, unsigned(threads), 1, 1, 0, nullptr, arguments, nullptr), "cuLaunchKernel");
}

void Device::synchronize() const { cuda_.check(cuda_.ctxSynchronize(), "cuCtxSynchronize"); }

} // namespace kp::gpu
