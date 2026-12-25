#pragma once
// Когда стоит звать потоки и как запускать независимые задания. Разбудить поток дороже, чем сделать малую
// работу самому, поэтому стадия кадра идёт одним потоком, пока работы меньше её порога. Расписание потоков
// внутри кадра — FrameScheduler; здесь только пороги и запуск заданий в общем пуле (WorkerPool).

#include "FloatEnvironment.h"
#include <math/WorkerPool.h>
#include <algorithm>

namespace kp {

// Порог числа элементов стадии, с которого она идёт потоками.
constexpr size_t kParallelPairs = 256;    // пар-кандидатов
constexpr size_t kParallelContacts = 256; // касаний
constexpr size_t kParallelBodies = 512;   // тел
constexpr size_t kParallelPackets = 32;   // пачек: восемь касаний решаются одной командой AVX2

// Конец кадра с непрерывным столкновением быстрых тел идёт потоками уже с 64 тел и блоками по 8, как
// b3FinalizeBodiesTask у Box3D (minRange 8): быстрое тело дорого, и такие тела идут подряд.
constexpr size_t kParallelFinalize = 64; // тел
constexpr size_t kFinalizeGrain = 8;     // тел в блоке

// Уровень расписания касаний (ContactSchedule) короче этого решает один поток: ожидание потоков дороже работы.
constexpr size_t kMinBatchesForParallelLevel = 8; // пачек

// Основной шаг поднимает пул потоков ради решения, только если касаний не меньше этого.
constexpr size_t kMinContactsForPool = 121;

inline bool shouldRunParallel(size_t count, size_t minimum) {
    return count >= minimum && WorkerPool::shared().threads() > 1;
}

// Задания job(0) … job(count − 1) в пуле. Кадр считается с обнулением субнормальных чисел, а давно созданные
// потоки пула — в своём режиме, поэтому каждое задание идёт в режиме вызывающего и возвращает потоку прежний.
template<class Job> void runOnPool(size_t count, const Job& job) {
    const auto mode = FloatControl::read();
    WorkerPool::shared().run(count, [&](size_t i) {
        const ScopedFloatControl control(mode);
        job(i);
    });
}

} // namespace kp
