#include "Device.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <stdexcept>

namespace kp::gpu {
namespace {

constexpr int kMultiprocessorCount = 16; // CU_DEVICE_ATTRIBUTE_MULTIPROCESSOR_COUNT
constexpr int kJitErrorLog = 5, kJitErrorLogSize = 6; // CU_JIT_ERROR_LOG_BUFFER, …_SIZE_BYTES

// Замер по ядрам на карте (KP_CARD_PROFILE=1): после каждого запуска запуск ждёт карту, время ядра — вместе с ожиданием
// (около 40 мкс на запуск: малые ядра завышены, кадр дольше обычного — сравнивать ядра между собой, а не с кадром без замера).
// Печать при выходе, от дорогих к дешёвым; на процессоре то же даёт KP_HOST_PROFILE.
struct KernelCost {
    std::string name;
    double ms = 0;
    long long launches = 0, lanes = 0;
};
struct Profile {
    const bool on = std::getenv("KP_CARD_PROFILE") != nullptr;
    std::map<Function, KernelCost> costs;
    ~Profile() {
        std::vector<KernelCost> rows;
        for (const auto& [kernel, cost] : costs)
            if (cost.launches > 0) rows.push_back(cost);
        std::sort(rows.begin(), rows.end(), [](const KernelCost& a, const KernelCost& b) { return a.ms > b.ms; });
        for (const KernelCost& row : rows) std::printf("ядро %-24s %10.1f мс  запусков %8lld  нитей %12lld\n", row.name.c_str(), row.ms, row.launches, row.lanes);
    }
} profile;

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
    if (profile.on) profile.costs[kernel].name = name;
    return kernel;
}

void Device::launch(Function kernel, int count, void** arguments, int threads) const {
    const unsigned blocks = unsigned((count + threads - 1) / threads);
    const auto from = std::chrono::steady_clock::now();
    cuda_.check(cuda_.launchKernel(kernel, blocks > 0 ? blocks : 1, 1, 1, unsigned(threads), 1, 1, 0, nullptr, arguments, nullptr), "cuLaunchKernel");
    if (!profile.on) return;
    synchronize();
    KernelCost& cost = profile.costs[kernel];
    cost.ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - from).count(), ++cost.launches, cost.lanes += count;
}

void Device::synchronize() const { cuda_.check(cuda_.ctxSynchronize(), "cuCtxSynchronize"); }

} // namespace kp::gpu
