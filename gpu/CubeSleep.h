#pragma once
// Сон островов массового режима со стороны процессора (ядра — kernels/SleepKernels.cu): счёт покоя тел, решение кадра — какие
// острова спят, — и пробуждение всех. Спящий остров кадру почти ничего не стоит: его тела стоят, пары не решаются. Правила — в
// SleepKernels.cu; тело, тронутое снаружи, отмечает CubeBodies (счёт покоя меньше нуля).

#include "Device.h"

namespace kp::gpu {

class CubeSleep {
public:
    // dynamic — тел в ряду подвижных; speed — порог скорости сна, м/с; time — время покоя до сна, с.
    CubeSleep(const Device& device, int dynamic, float speed, float time);
    DeviceArray<float>& rest() { return rest_; }   // сколько каждое тело покоится, с (RigidArrays::rest)
    DeviceArray<int>& asleep() { return asleep_; } // спит ли оно (RigidArrays::asleep)
    // Решение кадра по островам (корни parent, признак «есть пары с точками» touched): спящим телам — islandOf = kAsleep.
    // Вызывается после закреплений островов, до cubeIslandSmall.
    void decide(void* rigid, void* parent, void* touched, void* islandOf);
    // Конец кадра dt, с: счёт покоя тел.
    void count(void* rigid, float dt);
    // Кадр без пар с точками: островов нет — не спит никто. Ответ — мог ли кто-то спать (тогда islandOf тел — заново).
    bool wakeAll();
    int sleepers() const; // сколько тел спит

private:
    const Device& device_;
    Function count_, mark_, sleep_;
    DeviceArray<float> rest_;
    DeviceArray<int> asleep_, marks_; // marks_ — отметки островов кадра по корням
    int dynamic_;
    float speed_, time_;
    bool decided_ = false; // было решение с прошлого wakeAll: кто-то может спать
};

} // namespace kp::gpu
