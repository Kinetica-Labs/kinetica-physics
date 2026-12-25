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

Device::Device(const char* ptx, const CudaDriver& driver) : m_cuda(driver) {
    m_cuda.check(m_cuda.deviceGet(&m_device, 0), "cuDeviceGet");
    m_cuda.check(m_cuda.ctxCreate(&m_context, 0, m_device), "cuCtxCreate");
    char log[8192] = {};
    int options[] = {kJitErrorLog, kJitErrorLogSize};
    void* values[] = {log, reinterpret_cast<void*>(std::uintptr_t(sizeof(log)))};
    const Result loaded = m_cuda.moduleLoadDataEx(&m_module, ptx, 2, options, values);
    if (loaded != 0) {
        m_cuda.ctxDestroy(m_context);
        throw std::runtime_error(std::string("PTX не загружен: ") + log);
    }
}

Device::~Device() {
    if (m_module) m_cuda.moduleUnload(m_module);
    if (m_context) m_cuda.ctxDestroy(m_context);
}

std::string Device::name() const {
    char text[256] = {};
    m_cuda.check(m_cuda.deviceGetName(text, int(sizeof(text)), m_device), "cuDeviceGetName");
    return text;
}

int Device::multiprocessors() const {
    int count = 0;
    m_cuda.check(m_cuda.deviceGetAttribute(&count, kMultiprocessorCount, m_device), "cuDeviceGetAttribute");
    return count;
}

int Device::registers(Function kernel) const {
    int value = 0;
    m_cuda.check(m_cuda.funcGetAttribute(&value, 4, kernel), "cuFuncGetAttribute"); // CU_FUNC_ATTRIBUTE_NUM_REGS
    return value;
}

int Device::localBytes(Function kernel) const {
    int value = 0;
    m_cuda.check(m_cuda.funcGetAttribute(&value, 3, kernel), "cuFuncGetAttribute"); // CU_FUNC_ATTRIBUTE_LOCAL_SIZE_BYTES
    return value;
}

Function Device::function(const char* name) const {
    Function kernel = nullptr;
    m_cuda.check(m_cuda.moduleGetFunction(&kernel, m_module, name), name);
    if (profile.on) profile.costs[kernel].name = name;
    return kernel;
}

void Device::launch(Function kernel, int count, void** arguments, int threads) const {
    const unsigned blocks = unsigned((count + threads - 1) / threads);
    const auto from = std::chrono::steady_clock::now();
    m_cuda.check(m_cuda.launchKernel(kernel, blocks > 0 ? blocks : 1, 1, 1, unsigned(threads), 1, 1, 0, nullptr, arguments, nullptr), "cuLaunchKernel");
    if (!profile.on) return;
    synchronize();
    KernelCost& cost = profile.costs[kernel];
    cost.ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - from).count(), ++cost.launches, cost.lanes += count;
}

void Device::synchronize() const { m_cuda.check(m_cuda.ctxSynchronize(), "cuCtxSynchronize"); }

} // namespace kp::gpu
