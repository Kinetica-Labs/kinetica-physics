#pragma once
// Ожидание соседнего потока без сна (ContactLevels, cubeWideSolveColors): оно длится доли микросекунды. Но если соседа сняла с
// ядра система, крутящиеся потоки не дают ему вернуться, поэтому после kSpinsBeforeYield пауз поток уступает ядро на каждом шаге.

#include <thread>

namespace kp {

constexpr long kSpinsBeforeYield = 1024;

// Шаг ожидания номер spins (с нуля).
inline void relax(long spins) {
    if (spins >= kSpinsBeforeYield) return std::this_thread::yield();
#if defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#endif
}

} // namespace kp
