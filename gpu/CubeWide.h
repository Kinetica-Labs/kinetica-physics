#pragma once
// Большие острова массового режима у процессора — пачками пар на широких числах, как подготовленные контакты Box3D
// (contact_solver_wide.inl, b3PrepareContactsTask): раз за кадр пачка на каждые kWide мест цвета (постоянное за кадр —
// касательные, массы трения, импульсы), раз на подшаг — плечи, зазоры и массы вдоль нормали, на фазу — решение пачками, после
// подшагов — импульсы обратно в записи пар. Ядра — gpu/host/WidePairs.h; у карты этого пути нет (cubeLayout — ширина 0).

#include "Device.h"

#include <cstdint>
#include <memory>
#include <vector>

namespace kp::gpu {

class CubeWide {
public:
    // width — пар в пачке, packBytes — размер пачки (cubeLayout).
    CubeWide(const Device& device, int width, int packBytes);
    // Пачки кадра: цвета с парами больших островов (big[c] > 0) кроме переполнения; starts и counts — их места в списке по цветам.
    // Аргументы — адреса аргументов ядер, как у CubeSystem; step — постоянные подшага.
    void prepare(void* rigid, void* colored, void* coloredExtra, void* inIsland, void* chain, const std::vector<int>& starts, const std::vector<int>& counts,
                 const std::vector<int>& big, int overflow, const void* step);
    // Позы тел сдвинулись: плечи, зазоры и массы вдоль нормали пачек — пересчитать до их решения. Сам пересчёт — в первом решении
    // после правки (solveColors, если запуск берёт все пачки, иначе placeNow): позы меняет только cubeIntegratePositions.
    void place();
    // Фаза 0–2 цвета color пачками; false — у цвета нет пачек (решает cubeSolvePairs).
    bool solve(size_t color, void* rigid, void* colored, void* coloredExtra, void* inIsland, void* chain, void* change, int first, int count, int phase,
               const void* step);
    // Фаза 0–2 цветов colors (у каждого есть пачки, has) одним запуском: потоки идут по цветам по очереди, не засыпая между ними.
    void solveColors(const std::vector<int>& colors, const std::vector<int>& starts, const std::vector<int>& counts, void* rigid, void* colored, void* coloredExtra,
                     void* inIsland, void* chain, void* change, int phase, const void* step);
    bool has(size_t color) const { return color < base_.size() && base_[color] >= 0; }
    void keep(void* colored); // импульсы пачек — в записи пар: их читают отскок и следующий кадр

private:
    const Device& device_;
    Function prepare_, place_, solve_, solveColors_, keep_;
    int width_, packBytes_;
    std::unique_ptr<DeviceArray<std::uint8_t>> packs_;
    size_t capacity_ = 0; // пачек, под которые отведена память
    std::vector<int> base_; // первая пачка каждого цвета; −1 — у цвета пачек нет
    int total_ = 0;         // пачек кадра
    bool stale_ = false;    // позы сдвинулись после размещения пачек (place)
    void placeNow();        // размещение всех пачек отдельным проходом, если оно нужно
    std::vector<int> runs_; // цвета запуска solveColors — по четыре числа (CubeKernels.cu, cubeWideSolveColors)
    std::vector<int> zeros_; // нули для счётчиков claims_ — без новой памяти на каждый запуск
    std::unique_ptr<DeviceArray<int>> runArray_, claims_;
};

} // namespace kp::gpu
