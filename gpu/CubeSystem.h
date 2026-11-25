#pragma once
// Массовый режим M2 (research/gpu.md): бруски на карте во float (модуль KernelsFloat), весь кадр там же — сетка, пары,
// точки контакта, раскраска пар, мягкий шаг Box3D на подшагах (kernels/CubeKernels.cu). Процессор ставит ядра в очередь
// и читает с карты только числа: пар с точками, неокрашенных и пар каждого цвета.

#include "Device.h"

#include <functional>
#include <memory>
#include <vector>

namespace kp::gpu {

class CubeSystem {
public:
    struct Settings {
        float halfExtent = 0.05f;                               // ребро куба 10 см
        float density = 1000;                                   // кг/м³
        float boxLow[3] = {-6, 0, -6}, boxHigh[3] = {6, 14, 6}; // ящик: пол и четыре стенки, м
        float gravity[3] = {0, -9.81f, 0};
        int substeps = 4;
        float contactHertz = 30, dampingRatio = 10, maxPush = 3; // мягкость контакта и скорость выталкивания, м/с, — как у Box3D
        float friction = 0.6f, damping = 0;                     // damping — 1/с
        float speculative = 0.01f;                              // запас точек у неподвижной пары, м
        float recycleDistance = 0.001f;                         // площадка переносится без поиска до этого сдвига, м (H118)
        int pairsPerBody = 12;                                  // ёмкость списка пар на тело: у пирамиды их 7,7
        // Режимы для сравнения (абляции): без тёплого старта между кадрами, без него на подшагах, без расслабления.
        bool carryImpulses = true, warmStart = true, relax = true;
    };
    struct Report {
        float deepest;   // наибольшее перекрытие в начале кадров с прошлого отчёта, м
        int pairs;       // пар в последнем кадре; больше ёмкости — лишние отброшены
        int touching;    // из них пар с точками
        int colors;      // цветов раскраски
        int reused;      // площадок, перенесённых без поиска, с прошлого отчёта
        int capacity;    // ёмкость списка пар
        int broken;      // нечисел в позициях
        float meanSpeed; // средняя скорость тел, м/с
    };
    // positions — по три числа на куб, м; кубы без поворота и в покое.
    CubeSystem(const std::vector<float>& positions, const Settings& settings);
    ~CubeSystem();
    // Стадии кадра — для наблюдателя снаружи шага (замер времени по стадиям: ему достаточно finish()).
    enum class Stage { Pairs, Manifolds, Coloring, Solve };
    void step(float dt, const std::function<void(Stage)>& after = nullptr);
    void finish() const { device_.synchronize(); }
    Report report();
    std::vector<float> positions() const; // по три числа на куб, м

private:
    struct Buffers;
    struct Kernels;
    void sortByCell();
    void findPairs();
    void findPatches(float dt, int previous);
    void scan(void* counts, void* starts, int n);
    int compact();
    void color(int active);
    void groupByColor(int active);
    void solve(int phase, float h);

    Device device_;
    Settings settings_;
    int dynamic_, count_, capacity_, cells_, touching_ = 0, pairWords_ = 0; // pairWords_ — слов по четыре байта в паре решателя
    std::vector<int> colorCount_, colorStart_; // пары каждого цвета последнего кадра и их начало в списке по цветам
    std::unique_ptr<Buffers> buffers_;
    std::unique_ptr<Kernels> kernels_;
};

} // namespace kp::gpu
