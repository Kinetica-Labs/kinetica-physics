// Воспроизводит только снятие метки времени. Один вызов на интервал, накопление защищено от удаления.
#include <box3d/base.h>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>

namespace {
using Clock = std::chrono::steady_clock;
constexpr int samples = 100000;
volatile double measuredSum;

template<class Read> double cost(Read read) {
    const auto start = Clock::now();
    double sum = 0;
    for (int i = 0; i < samples; ++i) {
        std::atomic_signal_fence(std::memory_order_seq_cst);
        sum += read();
    }
    const auto end = Clock::now();
    measuredSum = sum;
    if (!(sum >= 0)) std::abort();
    return std::chrono::duration<double, std::nano>(end-start).count()/samples;
}

double steadyCost() {
    auto last = Clock::now();
    return cost([&]() {
        const auto now = Clock::now();
        const auto elapsed = std::chrono::duration<double, std::milli>(now-last).count();
        last = now;
        return elapsed;
    });
}

double nativeCost() {
    auto ticks = b3GetTicks();
    return cost([&]() { return b3GetMillisecondsAndReset(&ticks); });
}
}

int main() {
    std::puts("round,empty_ns,k_ns,b_ns");
    for (int round = 0; round < 5; ++round) {
        double ns[3]{};
        for (int i = 0; i < 3; ++i) {
            const int program = (round+i)%3;
            if (program == 0) ns[0] = cost([]() { return 1e-6; });
            if (program == 1) ns[1] = steadyCost();
            if (program == 2) ns[2] = nativeCost();
        }
        std::printf("%d,%.9f,%.9f,%.9f\n", round+1, ns[0], ns[1], ns[2]);
    }
}
