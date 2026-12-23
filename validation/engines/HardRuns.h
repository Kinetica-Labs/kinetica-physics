#pragma once
// Экзамен трудных сцен (examples/scenes/HardScenes.h) для одного движка. Постройка идёт при разных запасах share до точного предела:
// ниже единицы она обязана рухнуть, выше — простоять. Строка JSON на прогон; таблица «сцена × движок» — hard_table.py.

#include "../../examples/scenes/HardScenes.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <functional>

namespace hard {

// Движок: по начальному миру — шаг, который ведёт свою копию сцены на dt секунд и пишет позы тел обратно.
using Stepper = std::function<void(kp::World&, double dt)>;
using Engine = std::function<Stepper(const kp::World&)>;

// Прогон с одним запасом; true — постройка устояла.
inline bool stands(const char* engine, const Engine& make, const HardScene& scene, double share) {
    kp::World world = scene.build(share);
    const kp::World start = world;
    const Stepper step = make(world);
    const int frames = int(scene.seconds * 60 + 0.5);
    double moved = 0, worst = 0, total = 0;
    int frame = 0;
    bool standing = true;
    while (standing && frame < frames) {
        const auto begin = std::chrono::steady_clock::now();
        step(world, 1.0 / 60), ++frame;
        const double spent = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
        total += spent, worst = spent > worst ? spent : worst;
        moved = scene.moved(start, world);
        standing = moved <= scene.limit; // нечисло — рухнула
    }
    std::printf("{\"engine\": \"%s\", \"scene\": \"%s\", \"share\": %.6g, \"stands\": %s, \"seconds\": %.3f, \"moved_mm\": %.4g, \"ms\": %.4g, \"worst_ms\": %.4g}\n",
                engine, scene.key, share, standing ? "true" : "false", frame / 60.0, moved < 1e6 ? 1e3 * moved : 1e9, total / frame, worst);
    std::fflush(stdout);
    return standing;
}

// Все запасы сцены, затем четыре деления пополам там, где кончаются прогоны, устоявшие подряд сверху.
inline void examine(const char* engine, const Engine& make, const HardScene& scene) {
    double fell = 0, stood = 0;
    for (double share : {2.0, 1.5, 1.3, 1.2, 1.15, 1.1, 1.06, 1.03, 1.01, 0.99, 0.97, 0.94, 0.9, 0.85, 0.8, 0.7, 0.6, 0.5}) {
        const bool holds = stands(engine, make, scene, share);
        if (fell == 0) (holds ? stood : fell) = share;
    }
    for (int i = 0; i < 4 && fell > 0 && stood > 0; ++i) {
        const double middle = (fell + stood) / 2;
        (stands(engine, make, scene, middle) ? stood : fell) = middle;
    }
}

} // namespace hard
