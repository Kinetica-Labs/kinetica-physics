#pragma once
#include "FloatEnvironment.h"
#include <math/WorkerPool.h>
#include <algorithm>

namespace kp::boxstep {
// Единицы порогов — кандидаты, площадки, тела и пачки AVX2 соответственно.
constexpr size_t kParallelPairs = 256;
constexpr size_t kParallelContacts = 256;
constexpr size_t kParallelBodies = 512;
constexpr size_t kParallelPackets = 32;
constexpr size_t kColorPackets = 16; // четыре задания по четыре пачки
// Внутри одного цвета подвижные тела различны. Перед созданием
// следующей однородной пачки PacketOrder заполняет предыдущую.
constexpr size_t kFirstColorContacts = (kColorPackets-1)*8+1;

inline bool pooled(size_t count, size_t minimum) {
    return count >= minimum && WorkerPool::shared().threads() > 1;
}

// Поиск работает в режиме вызывающего, решатель — с FTZ. У давно созданных
// потоков режим может быть другим. После задания возвращаем каждому его режим.
template<class Job> void dispatch(size_t count, const Job& job) {
    const auto mode = FloatControl::read();
    WorkerPool::shared().run(count, [&](size_t i) {
        const ScopedFloatControl control(mode);
        job(i);
    });
}

} // namespace kp::boxstep
