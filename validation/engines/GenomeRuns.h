#pragma once
// «Геном» постройки: что стало с каждым её стыком и когда. Стык — пара тел, касающихся в начале; его буква —
//   . держит,  H раскрылся с одного края (шарнир),  S сдвинулся вдоль,  O разошёлся весь,  P тела вошли друг в друга.
// Буквы считаются из поз, одинаково у любого движка, поэтому цепочки движков сравнимы: первый стык, который изменился не так, как у
// точного шага, — место, где начинается чужой обвал. Таблица — hard_table.py.

#include "OwnRuns.h"

#include <collision/PairFinder.h>

namespace hard {

constexpr double kMutation = 1e-4; // м: меньшее изменение стыка буквы не меняет

struct Seam {
    int a, b;
    kp::Vector3 normal;                                      // в осях тела a
    std::vector<std::pair<kp::Vector3, kp::Vector3>> points; // точка касания в осях тел a и b
};

inline std::vector<Seam> seamsOf(const kp::World& world) {
    std::vector<Seam> seams;
    for (const kp::ContactPair& pair : kp::PairFinder(world.bodies(), world.gravity).pairs(kp::Real(1e-3))) {
        if (!pair.inContact()) continue;
        const kp::Body &a = world.bodies()[size_t(pair.a)], &b = world.bodies()[size_t(pair.b)];
        Seam seam{pair.a, pair.b, a.orientation.rotateInverse(pair.manifold.normal), {}};
        for (const kp::ContactPoint& point : pair.manifold.points)
            if (point.separation < kMutation) seam.points.push_back({a.orientation.rotateInverse(point.onA - a.position), b.orientation.rotateInverse(point.onB - b.position)});
        seams.push_back(seam);
    }
    return seams;
}

// Буква — по наибольшему из трёх изменений; разошедшийся край считается, пока другой ещё касается.
inline char letterOf(const Seam& seam, const kp::World& world) {
    const kp::Body &a = world.bodies()[size_t(seam.a)], &b = world.bodies()[size_t(seam.b)];
    const kp::Vector3 normal = a.orientation.rotate(seam.normal);
    double nearest = std::numeric_limits<double>::infinity(), widest = -nearest, slid = 0;
    for (const auto& [onA, onB] : seam.points) {
        const kp::Vector3 between = b.position + b.orientation.rotate(onB) - a.position - a.orientation.rotate(onA);
        const double gap = double(between.dot(normal));
        nearest = std::min(nearest, gap), widest = std::max(widest, gap);
        slid = std::max(slid, double((between - kp::Real(gap) * normal).length()));
    }
    if (nearest > kMutation) return 'O';
    const double most = std::max({widest, slid, -nearest});
    return !(most > kMutation) ? '.' : most == widest ? 'H' : most == slid ? 'S' : 'P';
}

// Прогон до ухода за предел сцены или seconds секунд. Строка: стыки, буквы в конце и все смены букв [с, стык, буква].
inline void readGenome(const char* engine, const Engine& make, const HardScene& scene, double share, double seconds) {
    kp::World world = scene.build(share);
    const kp::World start = world;
    const std::vector<Seam> seams = seamsOf(start);
    const Stepper step = make(world);
    std::string letters(seams.size(), '.'), names, changes;
    for (const Seam& seam : seams) names += (names.empty() ? "\"" : ", \"") + std::to_string(seam.a) + "-" + std::to_string(seam.b) + "\"";
    int frame = 0;
    while (frame < int(seconds * 60 + 0.5) && scene.moved(start, world) <= scene.limit) {
        step(world, 1.0 / 60), ++frame;
        for (size_t s = 0; s < seams.size(); ++s) {
            const char letter = letterOf(seams[s], world);
            if (letter == letters[s]) continue;
            letters[s] = letter;
            changes += (changes.empty() ? "[" : ", [") + std::to_string(frame) + ", " + std::to_string(s) + ", \"" + letter + "\"]";
        }
    }
    std::printf("{\"engine\": \"%s\", \"scene\": \"%s\", \"share\": %.4g, \"frames\": %d, \"stands\": %s, \"seams\": [%s], \"letters\": \"%s\", \"changes\": [%s]}\n", engine,
                scene.key, share, frame, scene.moved(start, world) <= scene.limit ? "true" : "false", names.c_str(), letters.c_str(), changes.c_str());
    std::fflush(stdout);
}

inline void readGenomes(const char* engine, const Engine& make, const HardScene& scene) {
    for (double share : {0.9, 1.1}) readGenome(engine, make, scene, share, 3);
}

// Разбор команды: onlyScene — ключ сцены или nullptr. thrown и rain идут только в симметриях.
inline int runMode(const char* mode, const char* engine, const Engine& make, const char* onlyScene) {
    const std::pair<const char*, void (*)(const char*, const Engine&, const HardScene&)> modes[] = {{"limits", examine}, {"symmetry", compareSymmetries}, {"own", compareOwn}, {"genome", readGenomes}};
    const auto found = std::find_if(std::begin(modes), std::end(modes), [&](const auto& each) { return std::strcmp(each.first, mode) == 0; });
    if (found == std::end(modes)) return std::fprintf(stderr, "режим — limits, symmetry, own или genome\n"), 1;
    std::vector<HardScene> scenes = hardScenes();
    if (found->second == compareSymmetries || found->second == compareOwn) {
        scenes.push_back({"thrown", "бруски в движении", thrown, 3, [](const kp::World&, const kp::World&) { return 0.0; }, 1, {}, 3});
        scenes.push_back({"rain", "дождь: четыре столбика по 20 кубов", rain, 3, sideways, 0.02, {0, 2, 0}, 8});
    }
    for (const HardScene& scene : scenes)
        if (!onlyScene || std::strcmp(onlyScene, scene.key) == 0) found->second(engine, make, scene);
    return 0;
}

} // namespace hard
