// Процессор и карта — один ответ: каждая штатная сцена, которую берёт массовый режим, идёт двумя системами в ногу — ядра на
// процессоре (Settings::onProcessor) и на карте — с настройками окна (подшаги, частота и затухание касания, без воздуха и
// сна). Отказ — первый кадр, на котором состояние тела разошлось хоть одним битом: тело, поле, числа обеих.
//
//   gpu-same [ключ сцены …]     без ключей — все штатные сцены; KP_RIGID_PAIRS, KP_ISLAND_PAIRS, KP_SUBSTEPS, KP_HZ — настройки
//
// Код выхода — число сцен с расхождением.

#include "CubeScenes.h"

#include "../../examples/scenes/StandardScenes.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>

using namespace kp;

namespace {

int setting(const char* key, int otherwise) { return std::getenv(key) ? std::atoi(std::getenv(key)) : otherwise; }

gpu::CubeSystem::Settings settingsOf(gpu::CubeSystem::Settings s, bool onProcessor) {
    const StepSettings standard;
    s.substeps = setting("KP_SUBSTEPS", standard.substeps);
    s.contactHertz = s.staticHertz = float(setting("KP_HZ", int(gpu::scenes::kContactHertz))), s.dampingRatio = gpu::scenes::kContactDamping;
    s.rigidPairs = setting("KP_RIGID_PAIRS", s.rigidPairs), s.islandPairs = setting("KP_ISLAND_PAIRS", s.islandPairs);
    s.damping = 0, s.sleepSpeed = 0, s.onProcessor = onProcessor;
    return s;
}

// Первое поле, в котором два состояния тела расходятся; пусто — бит в бит.
std::string apart(const gpu::CubeSystem::State& a, const gpu::CubeSystem::State& b) {
    const struct {
        const char* name;
        const float *x, *y;
        int count;
    } fields[] = {{"центр", a.position, b.position, 3}, {"поворот", a.orientation, b.orientation, 4}, {"скорость", a.velocity, b.velocity, 3}, {"вращение", a.spin, b.spin, 3}};
    for (const auto& f : fields)
        for (int k = 0; k < f.count; ++k)
            if (std::memcmp(f.x + k, f.y + k, sizeof(float)) != 0) {
                char text[160];
                std::snprintf(text, sizeof text, "%s[%d]: процессор %.9g, карта %.9g", f.name, k, double(f.x[k]), double(f.y[k]));
                return text;
            }
    return "";
}

// Сцена в ногу на процессоре и на карте; true — бит в бит до момента проверки сцены.
bool same(const StandardScene& shown) {
    gpu::scenes::Scene scene;
    std::unique_ptr<gpu::CubeSystem> processor, card;
    try {
        const World world = shown.build();
        scene = gpu::scenes::sceneOf(world);
        const gpu::CubeSystem::Settings base = scene.settings;
        scene.settings = settingsOf(base, true), processor = gpu::scenes::systemOf(scene);
        scene.settings = settingsOf(base, false), card = gpu::scenes::systemOf(scene);
    } catch (const std::exception& refused) {
        std::printf("%-24s не берёт: %s\n", shown.key, refused.what());
        return true;
    }
    const int frames = int(shown.checkAt * 60 + 0.5);
    for (int n = 1; n <= frames; ++n) {
        processor->step(1.0f / 60), card->step(1.0f / 60), card->finish();
        const auto &p = processor->bodies().states(), &c = card->bodies().states();
        for (size_t i = 0; i < p.size(); ++i)
            if (const std::string differs = apart(p[i], c[i]); !differs.empty())
                return std::printf("%-24s РАСХОДИТСЯ на кадре %d, тело %zu, %s\n", shown.key, n, i, differs.c_str()), false;
    }
    std::printf("%-24s бит в бит, %d кадров\n", shown.key, frames);
    return true;
}

} // namespace

int main(int argc, char** argv) {
    int apartScenes = 0;
    for (const StandardScene& shown : standardScenes()) {
        bool chosen = argc == 1;
        for (int i = 1; i < argc; ++i) chosen = chosen || std::strcmp(argv[i], shown.key) == 0;
        if (chosen) apartScenes += same(shown) ? 0 : 1, std::fflush(stdout);
    }
    return apartScenes;
}
