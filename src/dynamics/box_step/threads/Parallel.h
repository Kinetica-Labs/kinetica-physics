#pragma once
#include "FloatEnvironment.h"
#include <math/WorkerPool.h>
#include <algorithm>

namespace kp::boxstep {
// Единицы порогов — кандидаты, площадки, тела и пачки AVX2 соответственно.
constexpr size_t kParallelPairs = 256;
constexpr size_t kParallelContacts = 256;
constexpr size_t kParallelBodies = 512;
// Конец кадра с CCD быстрых тел — потоками уже с 64 тел, пачками по 8, как b3FinalizeBodiesTask у Box3D (minRange 8): быстрые тела
// дороги и идут подряд, и при 400 сложных телах CCD посадки шёл одним потоком.
constexpr size_t kParallelFinalize = 64, kFinalizeGrain = 8;
constexpr size_t kParallelPackets = 32;
constexpr size_t kLeastShared = 8; // пачек: уровень областей короче решает один поток — ожидание дороже
constexpr size_t kPooledContacts = 121; // касаний: от стольких пул поднимается ради решения

inline bool pooled(size_t count, size_t minimum) {
    return count >= minimum && WorkerPool::shared().threads() > 1;
}

// Кадр считается с FTZ. У давно созданных потоков режим другой: после задания каждому возвращается его.
template<class Job> void dispatch(size_t count, const Job& job) {
    const auto mode = FloatControl::read();
    WorkerPool::shared().run(count, [&](size_t i) {
        const ScopedFloatControl control(mode);
        job(i);
    });
}

} // namespace kp::boxstep
