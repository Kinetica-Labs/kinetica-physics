#pragma once
// Сон массового режима со стороны процессора (ядра — kernels/SleepKernels.cu): счёт покоя тел, решение кадра — какие тела
// спят, — и пробуждение всех. Спящее тело кадру почти ничего не стоит: оно стоит, пары двух спящих не решаются. Правила — в
// SleepKernels.cu; тело, тронутое снаружи, отмечает CubeBodies (счёт покоя меньше нуля).

#include "Device.h"

namespace kp::gpu {

class CubeSleep {
public:
    // dynamic — тел в ряду подвижных; speed — порог скорости сна, м/с; time — время покоя до сна, с: тело покоится, пока не
    // ушло от опорной позы дальше speed · time; depth — сколько слоёв касания вокруг движущегося тела не спят (0 — весь остров).
    CubeSleep(const Device& device, int dynamic, float speed, float time, int depth);
    DeviceArray<float>& rest() { return m_rest; }   // сколько каждое тело покоится, с (RigidArrays::rest)
    DeviceArray<int>& asleep() { return m_asleep; } // спит ли оно (RigidArrays::asleep)
    DeviceArray<int>& loaded() { return m_loaded; } // пар с нагрузкой у тела в этом кадре: считает cubeIslandUnite
    // Решение кадра: острова — корни parent, touched — пар с точками у тела, colored — сами пары, active — их число;
    // спящим телам — islandOf = kAsleep. Вызывается после закреплений островов, до cubeIslandSmall.
    void decide(void* rigid, void* parent, void* touched, void* islandOf, void* colored, int active);
    // Конец кадра dt, с, после записи новых поз тел: счёт покоя и тишины.
    void count(void* rigid, float dt);
    // Кадр без пар с точками: островов нет — не спит никто. Ответ — мог ли кто-то спать (тогда islandOf тел — заново).
    bool wakeAll();
    int sleepers() const; // сколько тел спит

private:
    const Device& m_device;
    Function m_count, m_mark, m_spread, m_sleep;
    DeviceArray<float> m_rest, m_fromPosition, m_fromOrientation; // опорная поза покоя тела: три и четыре числа на тело
    DeviceArray<float> m_calm;                 // сколько вокруг тела никто не двигался, с
    DeviceArray<int> m_asleep, m_marks, m_level, m_loaded, m_held; // отметки островов кадра по корням; слой тела в волне пробуждения;
                                              // пар с нагрузкой у тела в этом кадре и в прошлом решении
    int m_dynamic, m_depth;
    float m_speed, m_time;
    bool m_decided = false; // было решение с прошлого wakeAll: кто-то может спать
};

} // namespace kp::gpu
