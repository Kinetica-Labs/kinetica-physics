// След сцены без окна (viewer --scene N --trace файл.jsonl [--frames N]): сцена в пяти шагах с настройками прибора (без воздуха
// и сна) — точный без предела отрезков (эталон), быстрый, как Box3D, массовый на процессоре и на карте. В файл — строка на кадр
// шага: {"way", "frame", "time", "bodies": [[x, y, z, w, qx, qy, qz], …]} в порядке тел сцены. В stdout — отход каждого шага от
// точного раз в секунду и наибольший за прогон: уход центра, мм, и угол между поворотами, градусы, — наибольшие по телам, с
// номером тела; последний столбец — массовый на ЦП против карты (0 — бит в бит). Одинаковое поведение разных шагов — отход в
// миллиметрах, не ноль; в хаотичной сцене (обрушение, дождь) пути расходятся у любых двух шагов, сравнивать там итог.
// --variant k > 0 — вариант сцены: скорость подвижных тел сдвинута на ±1 мм/с по каждой оси с зерном k (как study-overlap-spread),
// чтобы отличать поведение шага от лотереи хаотичной сцены.

#include "Viewer.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

using namespace kp;

namespace {

struct Way {
    const char* name;
    bool realtime, box3d;
    Viewer::Mass mass;
};

constexpr Way kWays[] = {{"точный", false, false, Viewer::Mass::Off},
                         {"быстрый", true, false, Viewer::Mass::Off},
                         {"как Box3D", true, true, Viewer::Mass::Off},
                         {"массовый ЦП", true, false, Viewer::Mass::Processor},
                         {"массовый карта", true, false, Viewer::Mass::Card}};

// Пары шагов в сводке: номера в kWays — эталон и сравниваемый.
constexpr int kPairs[][2] = {{0, 1}, {0, 2}, {0, 3}, {0, 4}, {3, 4}};

struct Pose {
    Vector3 at;
    Quaternion turn;
};
using Frames = std::vector<std::vector<Pose>>; // кадр → тело → поза; пусто — шаг сцену не взял

// Вариант variant > 0: импульс подвижных тел мира — плюс масса · 1 мм/с · (по оси число из [−1, 1)), зерно 1000 + variant.
void nudge(World& world, int variant) {
    std::uint64_t state = 1000 + std::uint64_t(variant);
    const auto roll = [&state] {
        std::uint64_t z = (state += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull, z = (z ^ (z >> 27)) * 0x94D049BB133111EBull, z ^= z >> 31;
        return Real(double(z >> 11) / 4503599627370496.0 - 1.0);
    };
    for (size_t i = 0; i < world.bodies().size(); ++i) {
        Body& body = world.body(BodyId(int(i)));
        if (!body.isStatic()) body.linearMomentum += (Real(1e-3) / body.mass.inverseMass) * Vector3{roll(), roll(), roll()};
    }
}

// Позы тел после каждого из frames кадров шага way в варианте variant; строки следа — в file, время счёта, мс на кадр, — в cost.
Frames run(size_t scene, const Way& way, int frames, int variant, std::FILE* file, double& cost) {
    Viewer viewer;
    viewer.realtime = way.realtime, viewer.box3d = way.box3d, viewer.massMode = way.mass, viewer.segmentLimit = 0;
    viewer.scene = scene;
    viewer.measure();
    if (variant > 0) {
        nudge(viewer.world, variant);
        if (way.mass != Viewer::Mass::Off) viewer.loadMass(); // массовый режим берёт мир при загрузке
    }
    Frames result;
    if (way.mass != Viewer::Mass::Off && !viewer.massError.empty()) return std::printf("%s: не берёт — %s\n", way.name, viewer.massError.c_str()), result;
    for (int frame = 1; frame <= frames; ++frame) {
        viewer.step();
        cost += viewer.lastStep / frames;
        std::vector<Pose>& poses = result.emplace_back();
        std::fprintf(file, "{\"way\":\"%s\",\"frame\":%d,\"time\":%.6f,\"bodies\":[", way.name, frame, frame * double(Viewer::kFrame));
        for (const Body& body : viewer.world.bodies()) {
            const Vector3 p = body.position;
            const Quaternion q = body.orientation;
            std::fprintf(file, "%s[%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g]", poses.empty() ? "" : ",", p.x, p.y, p.z, q.w, q.x, q.y, q.z);
            poses.push_back({p, q});
        }
        std::fputs("]}\n", file);
    }
    return result;
}

// Наибольший по телам отход поз b от a: уход центра, м, и угол поворота a⁻¹ b = (w, v), рад: 2 atan2(|v|, |w|) — точен и у
// малых углов и не требует единичной длины (поворот массового режима — во float).
struct Gap {
    double centre = 0, angle = 0;
    int moved = 0, turned = 0; // тела с наибольшим уходом и поворотом
};

Gap gapOf(const std::vector<Pose>& a, const std::vector<Pose>& b) {
    Gap most;
    for (size_t i = 0; i < a.size() && i < b.size(); ++i) {
        const Quaternion p = a[i].turn, q = b[i].turn;
        const Vector3 u{p.x, p.y, p.z}, v{q.x, q.y, q.z};
        const double w = p.w * q.w + u.dot(v), centre = (a[i].at - b[i].at).length();
        const double angle = 2 * std::atan2((p.w * v - q.w * u - u.cross(v)).length(), std::abs(w));
        if (centre > most.centre) most.centre = centre, most.moved = int(i);
        if (angle > most.angle) most.angle = angle, most.turned = int(i);
    }
    return most;
}

std::string cell(const Gap& gap) {
    if (gap.centre == 0 && gap.angle == 0) return "0 — бит в бит";
    char text[96];
    std::snprintf(text, sizeof text, "%.3g мм (тело %d), %.3g° (тело %d)", gap.centre * 1000, gap.moved, gap.angle * 180 / 3.14159265358979323846, gap.turned);
    return text;
}

// Строка сводки: кадры от first до last включительно, по паре — наибольший отход за них.
void printRow(const char* label, const std::vector<Frames>& runs, int first, int last) {
    std::printf("%s", label);
    for (const auto& pair : kPairs) {
        const Frames &a = runs[size_t(pair[0])], &b = runs[size_t(pair[1])];
        if (a.empty() || b.empty()) {
            std::printf("\t—");
            continue;
        }
        Gap most;
        for (int frame = first; frame <= last; ++frame) {
            const Gap gap = gapOf(a[size_t(frame)], b[size_t(frame)]);
            if (gap.centre > most.centre) most.centre = gap.centre, most.moved = gap.moved;
            if (gap.angle > most.angle) most.angle = gap.angle, most.turned = gap.turned;
        }
        std::printf("\t%s", cell(most).c_str());
    }
    std::printf("\n");
}

} // namespace

int printSceneTrace(size_t scene, int frames, const std::string& path, int variant) {
    if (frames <= 0) frames = int(std::ceil(sceneSeconds(scenes()[scene]) / double(Viewer::kFrame)));
    std::FILE* file = std::fopen(path.c_str(), "w");
    if (!file) return std::fprintf(stderr, "не открыть %s\n", path.c_str()), 2;
    std::printf("%s, %d кадров по 1/60 с\nшаг\tмс на кадр\n", scenes()[scene].title, frames);
    std::vector<Frames> runs;
    for (const Way& way : kWays) {
        double cost = 0;
        runs.push_back(run(scene, way, frames, variant, file, cost));
        std::printf("%s\t%.3f\n", way.name, cost);
        std::fflush(stdout);
    }
    std::fclose(file);
    std::printf("\nсекунды");
    for (const auto& pair : kPairs) std::printf("\t%s − %s", kWays[pair[1]].name, kWays[pair[0]].name);
    std::printf("\n");
    for (int second = 1; second * 60 <= frames; ++second) printRow(std::to_string(second).c_str(), runs, second * 60 - 1, second * 60 - 1);
    if (frames % 60 != 0) printRow("конец", runs, frames - 1, frames - 1);
    printRow("наибольший", runs, 0, frames - 1);
    return 0;
}
