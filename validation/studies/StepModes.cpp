// Каждая сцена в основном шаге: стандартный набор (вердикт сцены) и сцены с точным ответом (разрыв сочленений) при настройках
// окна — кадр 1/60 с, 8 подшагов, сон; у шага как Box3D жёсткость 60/120 Гц, как в окне при 8 подшагах.
// Отказ — сцена, которая проходила, перестала проходить, или разрыв сочленений вырос выше записанного предела.
//
// Зачем: сочленения шага как Box3D (M) были разорваны с его появления (маятник 230 мм, цепь — метры), и четыре дня этого не
// видел ни один замер — их принимали по скорости на сценах с кубами и по позам «бит в бит с прежней сборкой» (2026-12-13).
// Известные отказы перечислены явно, с числом на 2026-12-13: их видно, и новая правка не может спрятать новый.
//
//   study-step-modes        — проверка (код выхода 1 при отказе), строка на сцену и шаг
#include "../../examples/scenes/ExactScenes.h"
#include "../../examples/scenes/StandardScenes.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

using namespace kp;

namespace {

// Сцены стандартного набора, которые в шаге не проходят свой вердикт сейчас, — что видно на 2026-12-13 (Linux, clang 14).
struct Known {
    const char* key;
    const char* seen;
};
const Known kKnownFailures[] = {
    {"slope", "брусок с трением 0.2 прошёл 1.6063 м вместо 1.6029"},
    {"stack", "тело 2 сдвинулось на 1.4 мм"},
    {"pyramid", "тело 32 сдвинулось на 1.0 мм"},
    {"drift", "импульс системы ушёл на 3.76e-08 от суммы импульсов тел"},
    {"far", "тело 32 сдвинулось на 1.0 мм — как пирамида в начале координат, от удаления ответ не зависит"},
};
const Known* known(const char* key) {
    for (const Known& k : kKnownFailures)
        if (std::strcmp(k.key, key) == 0) return &k;
    return nullptr;
}

// Наибольший разрыв сочленений за 2 с у сцен с точным ответом, м: замер 2026-12-13 с запасом в полтора раза.
double gapLimit(const char* key) {
    const struct { const char* key; double limit; } m[] = {{"pendulum", 0.4e-3}, {"gyroscope", 0.9e-3}, {"cone", 0.3e-3},
                                                           {"crank", 0.6e-3},    {"chain100", 18e-3},  {"beam", 66e-3}};
    for (const auto& row : m)
        if (std::strcmp(row.key, key) == 0) return row.limit;
    return 1e-3;
}

void configure(World& world) {
    world.method = StepMethod::Realtime, world.sleeping = true;
    world.sleepSpeed = Real(0.05), world.sleepTime = 2;
    world.settings.substeps = 8;
    world.settings.jointHertz = Real(120);
}

// Вердикт сцены стандартного набора и наибольший разрыв сочленений, м.
std::pair<std::string, double> runStandard(const StandardScene& scene) {
    World world = scene.build();
    const World start = world;
    configure(world);
    std::string verdict = "вердикт не взят";
    double gap = 0;
    const int frames = int(scene.seconds * 60 + 0.5), check = int(scene.checkAt * 60 + 0.5);
    for (int frame = 1; frame <= frames; ++frame) {
        if (scene.control) scene.control(world, (frame - 1) / 60.0);
        world.step(Real(1) / 60);
        gap = std::fmax(gap, double(world.joints().largestError(world.bodies())));
        if (frame == check) verdict = scene.verdict(start, world);
    }
    return {verdict, gap};
}

int checkStandard() {
    int failures = 0;
    for (const StandardScene& scene : standardScenes()) {
        const auto [verdict, gap] = runStandard(scene);
        const Known* expected = known(scene.key);
        const bool passes = verdict.empty();
        const char* mark = passes ? (expected ? "ПРОШЛА (была в известных отказах — убрать оттуда)" : "как должна")
                                  : (expected ? "известный отказ" : "ОТКАЗ");
        if (!passes && !expected) ++failures;
        std::printf("%-12s разрыв %8.3f мм  %s%s%s\n", scene.key, 1e3 * gap, mark, passes ? "" : ": ", verdict.c_str());
    }
    return failures;
}

int checkExact() {
    int failures = 0;
    for (const ExactScene& scene : exactScenes()) {
        World world = scene.build();
        configure(world);
        double gap = 0;
        for (int frame = 0; frame < 120; ++frame) {
            world.step(Real(1) / 60);
            gap = std::fmax(gap, double(world.joints().largestError(world.bodies())));
        }
        const double limit = gapLimit(scene.key);
        const bool held = gap <= limit;
        failures += !held;
        std::printf("%-12s разрыв %8.3f мм  предел %.1f мм  %s\n", scene.key, 1e3 * gap, 1e3 * limit, held ? "держится" : "ОТКАЗ");
    }
    return failures;
}

} // namespace

int main() {
    const int failures = checkStandard() + checkExact();
    std::printf("%s: отказов %d\n", failures ? "ХУЖЕ" : "не хуже", failures);
    return failures ? 1 : 0;
}
