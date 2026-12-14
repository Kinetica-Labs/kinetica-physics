// Каждая сцена в каждом шаге: стандартный набор (вердикт сцены) и сцены с точным ответом (разрыв сочленений) при настройках
// окна — кадр 1/60 с, 8 подшагов, 4 обновления контакта, сон; у шага как Box3D жёсткость 60/120 Гц, как в окне при 8 подшагах.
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

enum class Step { K, M };
const char* name(Step step) { return step == Step::M ? "M" : "K"; }

// Сцены стандартного набора, которые в шаге не проходят свой вердикт сейчас, — что видно на 2026-12-13 (Linux, clang 14).
struct Known {
    const char* key;
    Step step;
    const char* seen;
};
const Known kKnownFailures[] = {
    {"slope", Step::K, "брусок с трением 0.2 прошёл 1.6063 м вместо 1.6029 (при сне и 4 обновлениях, как в окне)"},
    {"slope", Step::M, "брусок с трением 0.2 прошёл 1.6063 м вместо 1.6029"},
    {"stack", Step::M, "тело 2 сдвинулось на 1.4 мм"},
    {"pyramid", Step::M, "тело 32 сдвинулось на 1.0 мм"},
    {"heavy", Step::M, "тонна падает на пол, как у Box3D при 8 подшагах"},
    {"cradle", Step::M, "шар 1 после удара движется: 0.57 м/с"},
    {"chain", Step::M, "звено 1 движется: 0.151 м/с"},
    {"pile", Step::M, "тело 9 вышло из ящика"},
    {"drift", Step::M, "импульс системы ушёл на 3.76e-08 от суммы импульсов тел"},
    {"platforms", Step::M, "ящик на поворотном столе ушёл с места на 0.83 м: плечи стоят весь кадр, как у Box3D"},
    {"dominoes", Step::M, "костяшка 1 не упала: плечи стоят весь кадр, как у Box3D"},
    {"swing", Step::M, "энергия выросла на 39 Дж при вложенных 98: плечи стоят весь кадр, как у Box3D"},
    {"zeno", Step::K, "шар B не отскочил от удара 8,9 м/с (2026-12-14): упреждающий контакт ловит его до касания, а отскок — только у касающихся точек"},
    {"zeno", Step::M, "шар B в вершине третьего отскока на 1.0286 м вместо 1.0665 (2026-12-14)"},
    {"far", Step::M, "тело 32 сдвинулось на 1.0 мм — как пирамида в начале координат, от удаления ответ не зависит"},
};
const Known* known(const char* key, Step step) {
    for (const Known& k : kKnownFailures)
        if (k.step == step && std::strcmp(k.key, key) == 0) return &k;
    return nullptr;
}

// Наибольший разрыв сочленений за 2 с у сцен с точным ответом, м: замер 2026-12-13 с запасом в полтора раза.
double gapLimit(const char* key, Step step) {
    if (step == Step::K) return 1e-3;
    const struct { const char* key; double limit; } m[] = {{"pendulum", 0.4e-3}, {"gyroscope", 0.9e-3}, {"cone", 0.3e-3},
                                                           {"crank", 0.6e-3},    {"chain100", 18e-3},  {"beam", 66e-3}};
    for (const auto& row : m)
        if (std::strcmp(row.key, key) == 0) return row.limit;
    return 1e-3;
}

void configure(World& world, Step step) {
    world.realtime = true, world.box3d = step == Step::M, world.sleeping = true;
    world.sleepSpeed = Real(0.05), world.sleepTime = 2;
    world.soft.substeps = 8, world.soft.contactUpdates = 4;
    if (step == Step::M) world.soft.contactHertz = Real(60), world.soft.jointHertz = Real(120);
}

// Вердикт сцены стандартного набора и наибольший разрыв сочленений, м.
std::pair<std::string, double> runStandard(const StandardScene& scene, Step step) {
    World world = scene.build();
    const World start = world;
    configure(world, step);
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

int checkStandard(Step step) {
    int failures = 0;
    for (const StandardScene& scene : standardScenes()) {
        const auto [verdict, gap] = runStandard(scene, step);
        const Known* expected = known(scene.key, step);
        const bool passes = verdict.empty();
        const char* mark = passes ? (expected ? "ПРОШЛА (была в известных отказах — убрать оттуда)" : "как должна")
                                  : (expected ? "известный отказ" : "ОТКАЗ");
        if (!passes && !expected) ++failures;
        std::printf("%-12s %s  разрыв %8.3f мм  %s%s%s\n", scene.key, name(step), 1e3 * gap, mark, passes ? "" : ": ", verdict.c_str());
    }
    return failures;
}

int checkExact(Step step) {
    int failures = 0;
    for (const ExactScene& scene : exactScenes()) {
        World world = scene.build();
        configure(world, step);
        double gap = 0;
        for (int frame = 0; frame < 120; ++frame) {
            world.step(Real(1) / 60);
            gap = std::fmax(gap, double(world.joints().largestError(world.bodies())));
        }
        const double limit = gapLimit(scene.key, step);
        const bool held = gap <= limit;
        failures += !held;
        std::printf("%-12s %s  разрыв %8.3f мм  предел %.1f мм  %s\n", scene.key, name(step), 1e3 * gap, 1e3 * limit, held ? "держится" : "ОТКАЗ");
    }
    return failures;
}

} // namespace

int main() {
    int failures = 0;
    for (const Step step : {Step::K, Step::M}) failures += checkStandard(step) + checkExact(step);
    std::printf("%s: отказов %d\n", failures ? "ХУЖЕ" : "не хуже", failures);
    return failures ? 1 : 0;
}
