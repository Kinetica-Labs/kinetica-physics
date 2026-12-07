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
    DeviceArray<float>& rest() { return rest_; }   // сколько каждое тело покоится, с (RigidArrays::rest)
    DeviceArray<int>& asleep() { return asleep_; } // спит ли оно (RigidArrays::asleep)
    DeviceArray<int>& loaded() { return loaded_; } // пар с нагрузкой у тела в этом кадре: считает cubeIslandUnite
    // Решение кадра: острова — корни parent, touched — пар с точками у тела, colored — сами пары, active — их число;
    // спящим телам — islandOf = kAsleep. Вызывается после закреплений островов, до cubeIslandSmall.
    void decide(void* rigid, void* parent, void* touched, void* islandOf, void* colored, int active);
    // Конец кадра dt, с, после записи новых поз тел: счёт покоя и тишины.
    void count(void* rigid, float dt);
    // Кадр без пар с точками: островов нет — не спит никто. Ответ — мог ли кто-то спать (тогда islandOf тел — заново).
    bool wakeAll();
    int sleepers() const; // сколько тел спит

private:
    const Device& device_;
    Function count_, mark_, spread_, sleep_;
    DeviceArray<float> rest_, fromPosition_, fromOrientation_; // опорная поза покоя тела: три и четыре числа на тело
    DeviceArray<float> calm_;                 // сколько вокруг тела никто не двигался, с
    DeviceArray<int> asleep_, marks_, level_, loaded_, held_; // отметки островов кадра по корням; слой тела в волне пробуждения;
                                              // пар с нагрузкой у тела в этом кадре и в прошлом решении
    int dynamic_, depth_;
    float speed_, time_;
    bool decided_ = false; // было решение с прошлого wakeAll: кто-то может спать
};

} // namespace kp::gpu
