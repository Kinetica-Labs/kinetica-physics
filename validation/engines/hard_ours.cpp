// Экзамен трудных сцен четырьмя нашими шагами: E — точный, K — быстрый, M — как Box3D, G — массовый режим на процессоре.
//
//   compare-hard ДВИЖОК [limits|symmetry|own|genome] [ключ сцены]     строки JSON — в hard_table.py
//
// ДВИЖОК — E, K, M, G или all; у K и M через двоеточие — настройки SoftStep: M:conePoints=0,supportRatio=1. Так механизмы шага
// выключаются по одному, как гены, и видно, на каком держится сцена.

#include "GenomeRuns.h"

#include "../../gpu/probe/CubeScenes.h"

#include <math/WorkerPool.h>

#include <cstdlib>
#include <memory>
#include <sstream>
#include <stdexcept>

using namespace kp;

namespace {

const struct Knob {
    const char* name;
    Real SoftStep::*number;
    int SoftStep::*count;
} kKnobs[] = {{"conePoints", nullptr, &SoftStep::conePoints},     {"supportRatio", &SoftStep::supportRatio, nullptr}, {"contactHertz", &SoftStep::contactHertz, nullptr},
              {"contactDamping", &SoftStep::contactDamping, nullptr}, {"recycleDistance", &SoftStep::recycleDistance, nullptr}, {"pushSpeed", &SoftStep::pushSpeed, nullptr},
              {"relaxIterations", nullptr, &SoftStep::relaxIterations}, {"substeps", nullptr, &SoftStep::substeps},
              {"directContactRows", nullptr, &SoftStep::directContactRows}, {"contactUpdates", nullptr, &SoftStep::contactUpdates}, {"directIterations", nullptr, &SoftStep::directIterations}};

// Настройки окна: восемь подшагов, у быстрого — четыре поиска контакта; поверх них — «имя=число» через запятую.
SoftStep settingsOf(bool likeBox3d, const std::string& changes) {
    SoftStep soft;
    soft.substeps = 8, soft.contactUpdates = 4;
    if (likeBox3d) soft.contactHertz = Real(60), soft.jointHertz = Real(120);
    std::stringstream list(changes);
    for (std::string item; std::getline(list, item, ',');) {
        const size_t equals = item.find('=');
        const Knob* knob = nullptr;
        for (const Knob& each : kKnobs)
            if (item.substr(0, equals) == each.name) knob = &each;
        if (!knob || equals == std::string::npos) throw std::runtime_error("нет настройки " + item);
        const double value = std::atof(item.c_str() + equals + 1);
        if (knob->number) soft.*knob->number = Real(value);
        else soft.*knob->count = int(value);
    }
    return soft;
}

// Сна нет: он прятал бы медленное сползание.
hard::Stepper substeps(bool likeBox3d, const SoftStep& soft) {
    return [=](World& world, double dt) {
        world.realtime = true, world.box3d = likeBox3d, world.soft = soft;
        world.step(Real(dt));
    };
}

hard::Stepper massStep(const World& start) {
    gpu::scenes::Scene scene = gpu::scenes::sceneOf(start);
    gpu::CubeSystem::Settings& settings = scene.settings;
    settings.substeps = 8, settings.contactHertz = settings.staticHertz = 60, settings.dampingRatio = float(SoftStep().contactDamping);
    settings.onProcessor = true;
    const std::shared_ptr<gpu::CubeSystem> system = gpu::scenes::systemOf(scene);
    return [system](World& world, double dt) {
        system->step(float(dt)), system->finish();
        const auto& states = system->bodies().states();
        for (size_t i = 0; i < world.bodies().size(); ++i) gpu::scenes::copyMotion(states[i], world.body(BodyId(int(i))));
    };
}

hard::Engine engineOf(const std::string& name) {
    const std::string changes = name.size() > 2 ? name.substr(2) : "";
    switch (name[0]) {
    case 'E': return [](const World&) { return [](World& world, double dt) { world.step(Real(dt)); }; };
    case 'G': return massStep;
    case 'K': return [soft = settingsOf(false, changes)](const World&) { return substeps(false, soft); };
    case 'M': return [soft = settingsOf(true, changes)](const World&) { return substeps(true, soft); };
    }
    throw std::runtime_error("движок — E, K, M, G или all");
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) return std::fprintf(stderr, "compare-hard E|K|M|G|all [limits|symmetry|own|genome] [ключ сцены]\n"), 1;
    if (const char* threads = std::getenv("KP_THREADS")) WorkerPool::shared().resize(std::atoi(threads));
    const std::string chosen = argv[1];
    const std::vector<std::string> names = chosen == "all" ? std::vector<std::string>{"E", "K", "M", "G"} : std::vector<std::string>{chosen};
    for (const std::string& name : names)
        if (const int code = hard::runMode(argc > 2 ? argv[2] : "limits", name.c_str(), engineOf(name), argc > 3 ? argv[3] : nullptr)) return code;
}
