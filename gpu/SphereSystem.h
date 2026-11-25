#pragma once
// Массовый режим M1 (research/gpu.md): шары одного радиуса на карте во float (модуль KernelsFloat). Позиции и скорости
// живут на карте; кадр — очередь ядер без ожидания, ожидание одно — finish(). Каждый подшаг шары переставляются в памяти
// по ячейкам сетки, решатель — позиционный, Гаусс — Зейдель по ячейкам 27 цветов (Kernels.cu).

#include "Device.h"

#include <memory>
#include <vector>

namespace kp::gpu {

class SphereSystem {
public:
    struct Settings {
        float radius = 0.05f;                       // м
        float boxLow[3] = {-6, 0, -6}, boxHigh[3] = {6, 14, 6}; // ящик, м
        float gravity[3] = {0, -9.81f, 0};
        int substeps = 2, iterations = 4;
        float omega = 1.0f, damping = 0.1f;         // ω — множитель поправки за проход; damping — 1/с
        float stacking = 10;                        // масштаб масс по высоте: доля поправки верхнего шара пары
        int average = 0;                            // 1 — поправки соседей усредняются, 0 — складываются
    };
    // positions — по три числа на шар, м.
    SphereSystem(const std::vector<float>& positions, const Settings& settings);
    void step(float dt);
    void finish() const { device_.synchronize(); }
    std::vector<float> positions() const;
    // Наибольшее перекрытие двух шаров, м; deep — шаров с перекрытием больше tolerance; broken — нечисел в позициях.
    float deepestOverlap(float tolerance, int& deep, int& broken);
    int count() const { return count_; }

private:
    void substep(float h);
    void sortByCell();
    void scan();
    template <class T> std::unique_ptr<DeviceArray<T>> make(size_t count) { return std::make_unique<DeviceArray<T>>(device_, count); }

    Device device_;
    Settings settings_;
    int count_, nx_, ny_, nz_, cells_, blocks_;
    float cell_;
    std::unique_ptr<DeviceArray<float>> x_, previous_, velocity_, x2_, previous2_, velocity2_;
    std::unique_ptr<DeviceArray<int>> cellCount_, fill_, start_, blockSums_, cellOf_, order_, deep_, broken_;
    std::unique_ptr<DeviceArray<unsigned>> deepest_;
};

} // namespace kp::gpu
