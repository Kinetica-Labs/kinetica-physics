// Карта сцен без окна (viewer --map 1): каждая сцена окна в шагах как Box3D, быстрый, массовый на процессоре и на карте — с
// настройками прибора (без воздуха и сна). На строку сцены: берёт ли её шаг, итог проверки сцены (StandardScene::verdict) или
// наибольшая ошибка против точного ответа (ExactScene), счёт шага в мс на кадр; последний столбец — наибольшее расхождение центров
// тел массового режима на процессоре и на карте в конце сцены, м (0 — бит в бит). Управление сцены (control) и машина массовому
// режиму не передаются. Там же — берёт ли массовый режим сцену: блёклые строки списка сцен окна (knownMassRefusal).

#include "CubeScenes.h"
#include "HullEventsScene.h"
#include "Viewer.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace kp;

namespace {

struct Way {
    bool box3d;
    Viewer::Mass mass;
};

// Клетка карты и центры тел в конце сцены (пусто — шаг сцену не взял).
struct Run {
    std::string text;
    std::vector<Vector3> centres;
};

// Сколько секунд сцены считать: стандартной — до момента проверки, остальным — 3 с.
double secondsOf(const Scene& scene) { return scene.standard ? scene.standard->checkAt : 3.0; }

// Клетка: «не берёт: …», «улёт», итог проверки или ошибка точного ответа; через « | » — мс на кадр.
Run run(size_t index, Way way) {
    Viewer viewer;
    viewer.realtime = true, viewer.box3d = way.box3d, viewer.massMode = way.mass;
    viewer.scene = index;
    viewer.measure();
    if (way.mass != Viewer::Mass::Off && !viewer.massError.empty()) return {"не берёт: " + viewer.massError, {}};
    const Scene& scene = scenes()[index];
    const int frames = int(std::ceil(secondsOf(scene) / double(Viewer::kFrame)));
    double total = 0;
    for (int i = 0; i < frames; ++i) viewer.step(), total += viewer.lastStep;
    Run result;
    for (const Body& body : viewer.world.bodies()) result.centres.push_back(body.position);
    char cost[48], error[128];
    std::snprintf(cost, sizeof cost, " | %.3f мс", total / frames);
    const bool finite = std::all_of(result.centres.begin(), result.centres.end(), [](Vector3 c) { return std::isfinite(double(c.x + c.y + c.z)); });
    if (!finite) result.text = "улёт";
    else if (scene.standard) result.text = viewer.verdict.empty() ? "в допуске" : viewer.verdict;
    else if (scene.exact) result.text = (std::snprintf(error, sizeof error, "ошибка %.3g (%s)", viewer.worstError, scene.exact->quantity), error);
    else result.text = "считает";
    result.text += cost;
    return result;
}

// Наибольшее расхождение центров двух прогонов, м; «—», если один из них сцену не взял.
std::string spread(const Run& a, const Run& b) {
    if (a.centres.empty() || b.centres.empty() || a.centres.size() != b.centres.size()) return "—";
    double most = 0;
    for (size_t i = 0; i < a.centres.size(); ++i) most = std::max(most, double((a.centres[i] - b.centres[i]).length()));
    char text[32];
    return std::snprintf(text, sizeof text, "%.3g м", most), text;
}

std::vector<std::optional<std::string>>& massRefusals() {
    static std::vector<std::optional<std::string>> known(scenes().size());
    return known;
}

} // namespace

std::optional<std::string> knownMassRefusal(size_t scene) { return massRefusals()[scene]; }

std::string learnMassRefusal(size_t scene) {
    std::string refusal;
    if (hull_events::active(scene)) refusal = "записанные траектории идут без шага"; // её build() перезапустил бы показ записи
    else try {
        const World world = scenes()[scene].build();
        gpu::scenes::Scene built = gpu::scenes::sceneOf(world);
        built.settings.onProcessor = true;
        gpu::scenes::systemOf(built);
    } catch (const std::exception& e) {
        refusal = e.what();
    }
    return *(massRefusals()[scene] = refusal);
}

// Строка на сцену: номер, имя, клетки через табуляцию; сцена с записанными траекториями (hull_events) пропускается.
int printSceneMap() {
    using Mass = Viewer::Mass;
    std::puts("сцена\tкак Box3D\tбыстрый\tмассовый на ЦП\tна карте\tЦП − карта");
    for (size_t i = 0; i < scenes().size(); ++i) {
        if (hull_events::active(i)) continue;
        const Scene& scene = scenes()[i];
        const char* steered = scene.control || scene.vehicle ? " [управление сцены — только у шага World]" : "";
        const Run box3d = run(i, {true, Mass::Off}), fast = run(i, {false, Mass::Off}), processor = run(i, {false, Mass::Processor}), card = run(i, {false, Mass::Card});
        std::printf("%zu. %s%s\t%s\t%s\t%s\t%s\t%s\n", i + 1, scene.title, steered, box3d.text.c_str(), fast.text.c_str(), processor.text.c_str(),
                    card.text.c_str(), spread(processor, card).c_str());
        std::fflush(stdout);
    }
    return 0;
}
