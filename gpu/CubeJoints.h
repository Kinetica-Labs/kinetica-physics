#pragma once
// Сочленения массового режима на карте (kernels/JointKernels.cu): записи сочленений подряд по цветам и запуск их фаз, список
// тел с сочленениями (их острова — большие) и ключи соединённых пар тел (такие пары не сталкиваются). Топология сочленений
// не меняется, поэтому раскраска делается один раз на процессоре: порядок — по номерам сочленений, от потоков не зависит.
// Меняются на ходу только приводы (setDrive): их записи лежат отдельно и уходят на карту перед ближайшим проходом.

#include "CubeSystem.h"

#include <cstdint>

namespace kp::gpu {

class CubeJoints {
public:
    // Привод и пределы свободы шарнира или ползуна — поля SingleFreedomJoint во float; раскладка — как у JointDrive ядра.
    struct Drive {
        float speed = 0, strength = 0, lower = 0, upper = 0;
        int hold = 0, limited = 0;
    };
    // joints — сочленения движка как есть, в номерах тел сцены: шаровое, шарнир, ползун, жёсткое; привод скорости и пределы
    // хода — их же. Чего режим не считает (другой вид, пружина, трение, постоянная сила привода) — отказ со словами.
    // order — место тела сцены среди тел на карте; dynamic — подвижных тел (их номера на карте меньше).
    CubeJoints(const Device& device, const JointSet& joints, const std::vector<Body>& bodies, const std::vector<int>& order, int dynamic);
    // Фаза всех сочленений, цвет за цветом: 0 — тёплый старт, 1 — решение с мягкостью, 2 — расслабление. rigid — аргумент ядра
    // с массивами тел (RigidArrays), step — мягкость (biasRate, massScale, impulseScale) и подшаг h, с; backward — цвета с конца.
    void solve(void* rigid, int phase, const void* step, bool backward);
    // Привод сочленения joint (номер в наборе; шарнир или ползун): держать ли скорость driveSpeed, рад/с или м/с, и с какой
    // наибольшей силой driveStrength, Н·м или Н, — те же слова, что у SingleFreedomJoint.
    void setDrive(int joint, bool holdSpeed, float driveSpeed, float driveStrength);
    // Острова тел с сочленениями — большие: вызывается, когда пары островов сосчитаны, до признака малого острова. Тела с
    // сочленениями не спят: rest — счёт покоя тел (CubeSleep), без сна — нулевой указатель.
    void pinIslands(void* parent, void* touched, void* pairsIn, int limit, void* rest);
    // Ключи соединённых пар тел по возрастанию (RigidArrays::joined) и их число: поиск пар такие тела пропускает.
    const long long* joined() const { return joined_.pointer(); }
    int joinedCount() const { return pairs_; }

private:
    const Device& device_;
    Function solve_, solveDriven_, pin_;              // ядро сочленений: короткое и полное — для сцены с ползунами или приводами
    DeviceArray<std::uint8_t> records_;
    DeviceArray<int> jointed_;
    DeviceArray<long long> joined_;
    std::vector<int> colorStart_, colorCount_;
    std::vector<int> place_;                      // место сочленения набора среди записей по цветам; −1 — свободы с приводом у него нет
    std::vector<Drive> drives_;                   // приводы в порядке записей
    std::unique_ptr<DeviceArray<Drive>> onDevice_; // они же на карте; пусто, пока в сцене нет ни привода, ни пределов
    Address driveAddress_ = 0;                    // аргумент ядра: адрес приводов на карте или ноль
    bool stale_ = false;                          // приводы изменились и на карту ещё не ушли
    bool sliders_ = false;                        // в сцене есть ползуны
    int bodies_ = 0, pairs_ = 0;
};

} // namespace kp::gpu
