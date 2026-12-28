#pragma once
// Трудные постройки: тел мало, но стоят они только при верных силах опоры и трения, и предел, на котором они падают,
// известен точно.

#include "world/World.hpp"

#include <vector>

struct HardScene {
    const char* key;   // имя в данных замеров
    const char* title;
    // share — запас до точного предела: при share > 1 постройка обязана стоять, при share < 1 — рухнуть.
    kp::World (*build)(double share);
    double seconds;                                                // сколько она обязана простоять
    double (*moved)(const kp::World& start, const kp::World& now); // насколько ушла, м
    double limit;                                                  // ушла дальше — не устояла, м
    kp::Vector3 lookAt;                                            // куда смотреть в окне просмотра
    double distance;
};

const std::vector<HardScene>& hardScenes();
