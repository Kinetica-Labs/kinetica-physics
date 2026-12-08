#pragma once
// Ожидание соседнего потока без сна (ContactLevels, решатель пачками массового режима — cubeWideSolveColors): ожидание длится доли
// микросекунды, поэтому поток не засыпает. Если соседа сняла с ядра система (окно gpu-show идёт задачей планировщика Windows с
// пониженным приоритетом, его потоки теснят обычные), крутящиеся без сна потоки не давали ему вернуться — кадр дождя из 20 000
// кубов в окне шёл 0,7–3 с вместо 14 мс. Поэтому после kSpinsBeforeYield пауз поток уступает ядро на каждом шаге.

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
