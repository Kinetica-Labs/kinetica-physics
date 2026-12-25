// gpu-cubes — массовый режим M2: весь кадр на карте во float (CubeSystem). Каждые 60 кадров печатает мс на кадр, кадров в
// секунду, наибольшее перекрытие, число пар, нечисла и среднюю скорость кубов. Сцены:
//   по умолчанию — N кубов с ребром 10 см падают решёткой в ящик и ложатся кучей;
//   BENCH=сторона — трёхмерная пирамида кубов с ребром 40 см, как у сравнения с Box3D (validation/engines/common.h);
//   KP_SCENE=column — одна колонна из N кубов дождя на полу: падает ли она без соседей;
//   KP_SCENE=shapes — дождь N сложных тел (табурет, ёж, уголок, тор — составные из выпуклых кусков, CubeScenes.h), KP_SEED=k — их k-й набор поворотов;
//   KP_SCENE=chains — N звеньев цепей на шарнирах под потолком; KP_SCENE=cars — N тел: машинки на моторных колёсах и площадки
//   на ползунах, приводы переключаются на ходу; KP_SCENE=forces — N тел: дроны на внешних силах, ведомые толкатели и площадки.
// KP_JITTER_MM — размах начального сдвига кубов дождя и колонны вбок (по умолчанию 5 мм). KP_LIFT — зазор между слоями в столько
// раз больше (как у окна gpu-show: кубы падают выше и бьются быстрее). KP_SERIES=1 — строка JSON на
// каждом отчёте (ряд по времени), KP_REPORT_EVERY — отчёт раз в столько кадров (по умолчанию 60).
// KP_STAGES=1 — ещё время стадий кадра (с ожиданием карты после каждой: кадр от этого дольше).
// Абляции — что выключить у полной сборки: KP_NO_CARRY=1 (тёплый старт между кадрами), KP_NO_WARM=1 (тёплый старт на
// подшагах), KP_NO_RELAX=1 (расслабление), KP_RECYCLE_MM (0 — площадка всегда ищется), KP_SPECULATIVE_MM (запас точек).
// KP_PAIRS_PER_BODY — ёмкость списка пар на тело (память карты: у миллиона кубов в покое пар около одной на куб).
// KP_ISLANDS — пар в малом острове, решаемом в общей памяти (по умолчанию 32; 0 — весь решатель проходами по карте);
// KP_ISLAND_COLORS=0 — острова по цветам общей раскраски (ответ бит в бит с проходами по карте).
// KP_RIGID_PAIRS — остров не больше стольких пар решает нормали одной жёсткой задачей (Settings::rigidPairs; от 32, 0 — выключено, без ключа — 64).
// KP_SHOCK=1 — проход по опорам в малых островах (Settings::shockPropagation).
// KP_BLAST=кадр — с этого кадра взрывы в куче с силой щелчка окна gpu-show (радиус 1,5 м, 8 м/с): разброс кубов без мыши;
// вокруг ящика дождя тогда земля на 30 м (rain, apron): выброшенные кубы ложатся на неё;
// KP_BLASTS — сколько их, через 10 кадров, со сдвигом на метр вдоль x (по умолчанию 1); KP_BLAST_ROW=в ряду — взрывы решёткой
// с шагом 2 м по x и z, середина решётки — в середине кучи: 49 взрывов по 7 в ряду накрывают всю кучу дождя из 100 000 кубов.
// KP_SPEEDS=1 — у каждого отчёта: сколько тел идёт быстрее 1 мм/с, 1 см/с и 5 см/с, сколько улетело ниже пола, сколько спит и
// у скольких половина пути за последний кадр больше 5 см/с · кадр (их двигает выталкивание, а не скорость) — может ли куча
// уснуть (порог сна Box3D — 5 см/с, SleepKernels.cu).
// KP_RESTLESS=число — у каждого отчёта столько самых быстрых тел: номер, скорость центра, вращение, высота, спит ли — кто не
// даёт куче уснуть (в сцене shapes вид тела — номер mod 4: табурет, ёж, уголок, тор); у тел сцены из Body — ещё энергия:
// кинетическая ½ m v² + ½ ω·I ω и полная с высотой m g y, мДж: растёт ли она сама.
// KP_SLEEP=1 — сон островов (порог 5 см/с, как у Box3D): покоящиеся острова не считаются; KP_WAKE_DEPTH=слоёв — сон по телам:
// рядом с движущимся телом не спят столько слоёв касания (Settings::wakeDepth; без ключа — остров целиком).
// KP_DAMPING=1/с — вязкое затухание скорости и вращения (Settings::damping; без ключа — ноль): гаснет ли качание тел кучи.
// KP_HASH=1 — в конце хэш состояния всех тел (FNV-1a по байтам позы и скоростей): одинаков ли ответ бит в бит.
// KP_POSES=файл — в конце позы всех кусков: по строке «номер, тело, подвижный ли, вершин формы, центр, поворот w x y z, полуразмеры
// охвата»; тела друг в друге по ним ищет validation/studies/interpenetration.py — независимо от счётчиков движка (H149).
// В конце — строка JSON со всеми числами; KP_LABEL — её подпись. У пирамиды ещё наибольший уход куба от начальной позиции.
// Аргументы: число кубов [кадров [подшагов [слоёв решётки [частота контакта, Гц [частота контакта с неподвижным телом, Гц]]]]];
// без числа слоёв решётка — куб, без второй частоты она вдвое выше первой.

#include "CubeBodies.h"
#include "CubeScenes.h"
#include "CubeSystem.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <string>
#include <vector>

extern const char kKernelsFloatPtx[];

using kp::gpu::CubeSystem;
using namespace kp::gpu::scenes;

namespace {

// Регистры и локальная память на нить у главных ядер: от них зависит, сколько варпов прячут задержки памяти.
void printResources() {
    const kp::gpu::Device device(kKernelsFloatPtx);
    for (const char* name : {"cubeSolvePairs", "cubeManifolds", "cubePairWrite", "cubeClaim"}) {
        const kp::gpu::Function kernel = device.function(name);
        std::printf("  %-17s регистров %3d, локальной памяти %5d байт на нить\n", name, device.registers(kernel), device.localBytes(kernel));
    }
}

// Ключи абляций из окружения.
void applyKeys(CubeSystem::Settings& s) {
    s.carryImpulses = !std::getenv("KP_NO_CARRY"), s.warmStart = !std::getenv("KP_NO_WARM"), s.relax = !std::getenv("KP_NO_RELAX");
    if (const char* mm = std::getenv("KP_RECYCLE_MM")) s.recycleDistance = float(std::atof(mm)) / 1000;
    if (const char* mm = std::getenv("KP_SPECULATIVE_MM")) s.speculative = float(std::atof(mm)) / 1000;
    if (const char* pairs = std::getenv("KP_PAIRS_PER_BODY")) s.pairsPerBody = std::atoi(pairs);
    if (const char* islands = std::getenv("KP_ISLANDS")) s.islandPairs = std::atoi(islands);
    if (const char* rigid = std::getenv("KP_RIGID_PAIRS")) s.rigidPairs = std::atoi(rigid);
    if (const char* colors = std::getenv("KP_ISLAND_COLORS")) s.islandColors = std::atoi(colors) != 0;
    s.shockPropagation = std::getenv("KP_SHOCK") != nullptr;
    if (std::getenv("KP_SLEEP")) s.sleepSpeed = 0.05f;
    if (const char* depth = std::getenv("KP_WAKE_DEPTH")) s.wakeDepth = std::atoi(depth);
    if (const char* damping = std::getenv("KP_DAMPING")) s.damping = float(std::atof(damping));
}

// Уход подвижных тел вбок от начальной позиции, как у табло сравнения (common.h): наибольший, м, и сколько тел ушло больше
// чем на половину ребра бруска (у сложных тел — на 5 см) — упали.
struct Drift {
    double most = 0;
    int fallen = 0;
};

Drift driftOf(const Scene& scene, const std::vector<CubeSystem::State>& now) {
    Drift drift;
    const std::vector<kp::Vector3> start = startOf(scene);
    for (size_t k = 0; k < start.size(); ++k) {
        const double away = std::hypot(now[k].position[0] - start[k].x, now[k].position[2] - start[k].z);
        drift.most = std::max(drift.most, away), drift.fallen += away > (scene.bodies.empty() ? scene.boxes[k].half[0] : 0.05);
    }
    return drift;
}

struct Run {
    double total = 0, worst = 0, stages[4] = {};
    Drift drift;
    int every = 60; // кадров между отчётами
    CubeSystem::Report last{};
};

void printLine(const char* scene, size_t cubes, int substeps, int frame, double ms, const Run& run, bool staged) {
    const CubeSystem::Report& r = run.last;
    std::printf("%s кубов %zu, подшагов %d, кадр %d: %.2f мс, среднее %.2f мс (%.1f кадров/с), худший %.2f; перекрытие наибольшее %.2f мм (точек глубже 5 мм — %.0f за кадр), пар %d (с "
                "точками %d, цветов %d, переполнение %d, без поиска %.0f %%)%s, нечисел %d, средняя скорость %.3f м/с, уход наибольший %.2f мм\n", scene, cubes, substeps,
                frame, ms, run.total / frame, 1000 * frame / run.total, run.worst, 1000 * r.deepest, double(r.deepPoints) / run.every, r.pairs, r.touching, r.colors,
                r.overflowPairs, 100.0 * r.reused / (double(run.every) * std::max(r.pairs, 1)), r.pairs > r.capacity ? " (БОЛЬШЕ ЁМКОСТИ)" : "", r.broken, r.meanSpeed, 1000 * run.drift.most);
    if (staged)
        std::printf("  стадии, мс на кадр: пары %.2f, точки %.2f, раскраска %.2f, решатель %.2f\n", run.stages[0] / frame, run.stages[1] / frame,
                    run.stages[2] / frame, run.stages[3] / frame);
}

// Строка JSON со всеми числами отчёта; frame — кадр отчёта (ряд по времени), стадии — средние с начала.
void printJson(const char* scene, size_t cubes, const CubeSystem::Settings& s, int frame, const Run& run) {
    const char* label = std::getenv("KP_LABEL");
    const CubeSystem::Report& r = run.last;
    std::printf("{\"scene\":\"%s\",\"cubes\":%zu,\"label\":\"%s\",\"substeps\":%d,\"hertz\":%g,\"static_hertz\":%g,\"frame\":%d,\"frame_ms\":%.3f,\"stages_ms\":[%.3f,%.3f,%.3f,%.3f],"
                "\"overlap_mm\":%.3f,\"deep_points\":%.1f,\"speed\":%.4f,\"drift_mm\":%.3f,\"fallen\":%d,\"pairs\":%d,\"touching\":%d,\"reused\":%.3f,"
                "\"colors\":%d,\"busiest\":%d,\"chain\":%d,\"broken\":%d,\"capacity\":%d,\"asleep\":%d}\n", scene, cubes, label ? label : "", s.substeps,
                s.contactHertz, s.staticHertz, frame, run.total / frame, run.stages[0] / frame, run.stages[1] / frame, run.stages[2] / frame, run.stages[3] / frame,
                1000 * r.deepest, double(r.deepPoints) / run.every, r.meanSpeed, 1000 * run.drift.most, run.drift.fallen, r.pairs, r.touching,
                r.reused / (double(run.every) * std::max(r.pairs, 1)), r.colors, r.busiest, r.chain, r.broken, r.capacity, r.asleep);
}

// Сколько тел быстрее порогов: скорость тела — наибольшая из скорости центра и вращения на плече 5 см (полуребро куба дождя); тела
// ниже пола на метр (улетели за стенки и падают) считаются отдельно.
// before — состояния кадром раньше: путь центра за кадр.
void printSpeeds(const std::vector<CubeSystem::State>& states, const std::vector<CubeSystem::State>& before) {
    const double limits[3] = {0.001, 0.01, 0.05};
    int faster[3] = {}, gone = 0, pushed = 0;
    double longest = 0;
    for (size_t k = 0; k < states.size(); ++k) {
        const CubeSystem::State& s = states[k];
        const double path = std::hypot(s.position[0] - before[k].position[0], s.position[1] - before[k].position[1], s.position[2] - before[k].position[2]);
        if (s.position[1] >= -1) pushed += 30 * path > limits[2], longest = std::max(longest, path);
        const double speed = std::max<double>(std::hypot(s.velocity[0], s.velocity[1], s.velocity[2]), 0.05 * std::hypot(s.spin[0], s.spin[1], s.spin[2]));
        gone += s.position[1] < -1;
        for (int k = 0; k < 3 && s.position[1] >= -1; ++k) faster[k] += speed > limits[k];
    }
    const int asleep = int(std::count_if(states.begin(), states.end(), [](const CubeSystem::State& s) { return s.asleep; }));
    std::printf("  скорости: быстрее 1 мм/с — %d тел, 1 см/с — %d, 5 см/с — %d; ниже пола (улетели) — %d; спит — %d; путь за кадр быстрее порога сна — у %d, "
                "наибольший %.3f мм\n", faster[0], faster[1], faster[2], gone, asleep, pushed, 1000 * longest);
}

// Кинетическая энергия тела и его высота над нулём в единицах энергии, Дж: ½ m v² + ½ Σ I_k (ω·e_k)², m g y; e_k — главные
// оси тела в мире (поворот состояния), I_k — главные моменты.
std::pair<double, double> energyOf(const kp::Body& body, const CubeSystem::State& s) {
    const kp::Quaternion turn{s.orientation[0], s.orientation[1], s.orientation[2], s.orientation[3]};
    const kp::Vector3 spin = turn.rotateInverse({s.spin[0], s.spin[1], s.spin[2]}), inverse = body.mass.inverseInertia;
    const double mass = 1 / body.mass.inverseMass, speed = std::hypot(s.velocity[0], s.velocity[1], s.velocity[2]);
    const double turning = spin.x * spin.x / inverse.x + spin.y * spin.y / inverse.y + spin.z * spin.z / inverse.z;
    return {0.5 * mass * speed * speed + 0.5 * turning, mass * 9.81 * s.position[1]};
}

// Самые быстрые count тел (KP_RESTLESS): скорость — как в printSpeeds; bodies — тела сцены, если она из Body.
void printRestless(const std::vector<CubeSystem::State>& states, size_t count, const std::vector<kp::Body>& bodies) {
    const auto speedOf = [&](size_t k) {
        const CubeSystem::State& s = states[k];
        return std::max<double>(std::hypot(s.velocity[0], s.velocity[1], s.velocity[2]), 0.05 * std::hypot(s.spin[0], s.spin[1], s.spin[2]));
    };
    std::vector<size_t> order(states.size());
    for (size_t k = 0; k < order.size(); ++k) order[k] = k;
    count = std::min(count, order.size());
    std::partial_sort(order.begin(), order.begin() + std::ptrdiff_t(count), order.end(), [&](size_t a, size_t b) { return speedOf(a) > speedOf(b) || (speedOf(a) == speedOf(b) && a < b); });
    for (size_t n = 0; n < count; ++n) {
        const CubeSystem::State& s = states[order[n]];
        std::printf("  неспокойное тело %zu: центр %.4f м/с, вращение %.3f рад/с, место (%.2f, %.4f, %.2f) м, %s", order[n], std::hypot(s.velocity[0], s.velocity[1], s.velocity[2]),
                    std::hypot(s.spin[0], s.spin[1], s.spin[2]), s.position[0], s.position[1], s.position[2], s.asleep ? "спит" : "не спит");
        const std::pair<double, double> energy = order[n] < bodies.size() && bodies[order[n]].mass.inverseMass > 0 ? energyOf(bodies[order[n]], s) : std::pair<double, double>{};
        if (order[n] < bodies.size()) std::printf(", энергия: движения %.4f мДж, полная %.4f мДж", 1000 * energy.first, 1000 * (energy.first + energy.second));
        std::printf("\n");
    }
}

// Сколько пар в цветах раскраски: наименьший, средний по счёту и наибольший цвет; столько нитей получает запуск решателя.
void printColors(const CubeSystem::Report& r, int substeps) {
    std::vector<int> sizes = r.colorSizes;
    std::sort(sizes.begin(), sizes.end());
    if (sizes.empty()) return;
    std::printf("  цвета: %zu, пар в цвете — наименьшее %d, медиана %d, наибольшее %d; запусков решателя за кадр %d; у самого занятого тела %d пар, "
                "длина прохода %d пар\n", sizes.size(), sizes.front(), sizes[sizes.size() / 2], sizes.back(), int(sizes.size()) * 3 * substeps, r.busiest, r.chain);
    std::vector<int> islands = r.islandPairs;
    std::sort(islands.begin(), islands.end());
    if (islands.empty()) return;
    long long all = 0, upTo[4] = {}; // пар в островах до 32, 256, 4 096 пар и всех
    const int limits[4] = {32, 256, 4096, 1 << 30};
    for (int n : islands)
        for (int k = 0; k < 4; ++k) upTo[k] += n <= limits[k] ? n : 0;
    all = upTo[3];
    std::printf("  острова: %zu, пар в острове — медиана %d, наибольшее %d; доля пар в островах до 32 пар %.3f, до 256 %.3f, до 4096 %.3f\n",
                islands.size(), islands[islands.size() / 2], islands.back(), double(upTo[0]) / all, double(upTo[1]) / all, double(upTo[2]) / all);
}

// FNV-1a по байтам состояния всех тел.
// Позы всех кусков в файл path — строка на кусок, как в шапке (KP_POSES).
void writePoses(const CubeSystem& cubes, const char* path) {
    std::vector<float> position, orientation;
    cubes.poses(position, orientation);
    const std::vector<float> half = cubes.halfExtents();
    std::FILE* file = std::fopen(path, "w");
    for (size_t p = 0; file && p < cubes.pieceBodies().size(); ++p) {
        const kp::ConvexHull* hull = cubes.pieceShapes()[p]->hull();
        std::fprintf(file, "%zu %d %d %zu %.6f %.6f %.6f %.7f %.7f %.7f %.7f %.5f %.5f %.5f\n", p, cubes.pieceBodies()[p], int(p) < cubes.dynamicPieces(), hull ? hull->vertices().size() : 0,
                     position[3 * p], position[3 * p + 1], position[3 * p + 2], orientation[4 * p], orientation[4 * p + 1], orientation[4 * p + 2], orientation[4 * p + 3], half[3 * p],
                     half[3 * p + 1], half[3 * p + 2]);
    }
    if (file) std::fclose(file);
}

unsigned long long stateHash(const std::vector<CubeSystem::State>& states) {
    unsigned long long hash = 1469598103934665603ull;
    for (const CubeSystem::State& state : states) { // поза и скорости: 13 чисел подряд
        const auto* bytes = reinterpret_cast<const unsigned char*>(&state);
        for (size_t k = 0; k < offsetof(CubeSystem::State, asleep); ++k) hash = (hash ^ bytes[k]) * 1099511628211ull;
    }
    return hash;
}

// Взрыв number по счёту из blasts: в середине кучи со сдвигом на метр вдоль x на каждый следующий; при row > 0 — решёткой по
// row в ряду с шагом 2 м по x и z, середина решётки — в середине кучи.
void blastPile(CubeSystem& cubes, int number, int blasts, int row) {
    std::vector<float> position, orientation;
    cubes.poses(position, orientation);
    const int pieces = cubes.dynamicPieces();
    float centre[3] = {row > 0 ? 2 * float(number % row) - float(row - 1) : float(number), 0, row > 0 ? 2 * float(number / row) - float((blasts - 1) / row) : 0};
    for (int p = 0; p < pieces; ++p)
        for (int k = 0; k < 3; ++k) centre[k] += position[3 * p + k] / float(pieces);
    cubes.bodies().blast({centre[0], centre[1], centre[2]}, 1.5, 8);
}

int simulate(const Scene& scene, const char* name, int frames) {
    const std::unique_ptr<CubeSystem> system = systemOf(scene);
    CubeSystem& cubes = *system;
    Run run;
    const bool staged = std::getenv("KP_STAGES") != nullptr, series = std::getenv("KP_SERIES") != nullptr, speeds = std::getenv("KP_SPEEDS") != nullptr;
    std::vector<CubeSystem::State> before; // состояния кадром раньше отчёта
    if (const char* every = std::getenv("KP_REPORT_EVERY")) run.every = std::max(1, std::atoi(every));
    const char* blast = std::getenv("KP_BLAST"), *count = std::getenv("KP_BLASTS"), *row = std::getenv("KP_BLAST_ROW");
    const int firstBlast = blast ? std::atoi(blast) : 0, blasts = count ? std::atoi(count) : 1, blastRow = row ? std::atoi(row) : 0;
    if (staged) printResources();
    auto last = std::chrono::steady_clock::now();
    const auto after = [&](CubeSystem::Stage stage) {
        cubes.finish();
        const auto now = std::chrono::steady_clock::now();
        run.stages[int(stage)] += std::chrono::duration<double, std::milli>(now - last).count(), last = now;
    };
    for (int frame = 1; frame <= frames; ++frame) {
        if (blast && frame >= firstBlast && frame < firstBlast + 10 * blasts && (frame - firstBlast) % 10 == 0) blastPile(cubes, (frame - firstBlast) / 10, blasts, blastRow);
        if (scene.everyFrame) scene.everyFrame(cubes, frame - 1);
        const auto start = std::chrono::steady_clock::now();
        last = start;
        cubes.step(1.0f / 60, staged ? std::function<void(CubeSystem::Stage)>(after) : nullptr), cubes.finish();
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        run.total += ms, run.worst = std::max(run.worst, ms);
        if (speeds && frame % run.every == run.every - 1) before = cubes.states();
        if (frame % run.every != 0) continue;
        const std::vector<CubeSystem::State> states = cubes.states();
        run.last = cubes.report(), run.drift = driftOf(scene, states);
        if (series) printJson(name, scene.cubes, scene.settings, frame, run);
        else printLine(name, scene.cubes, scene.settings.substeps, frame, ms, run, staged);
        if (staged) printColors(run.last, scene.settings.substeps);
        if (speeds) printSpeeds(states, before);
        if (const char* restless = std::getenv("KP_RESTLESS")) printRestless(states, size_t(std::atoi(restless)), scene.bodies);
    }
    if (!series) printJson(name, scene.cubes, scene.settings, frames, run);
    if (std::getenv("KP_HASH")) std::printf("хэш состояния: %016llx (малых островов %d)\n", stateHash(cubes.states()), run.last.smallIslands);
    if (const char* path = std::getenv("KP_POSES")) writePoses(cubes, path);
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    const int count = argc > 1 ? std::atoi(argv[1]) : 100000, frames = argc > 2 ? std::atoi(argv[2]) : 300;
    const char* bench = std::getenv("BENCH");
    const char* kind = std::getenv("KP_SCENE");
    const auto is = [&](const char* name) { return !bench && kind && std::strcmp(kind, name) == 0; };
    const int layers = argc > 4 ? std::atoi(argv[4]) : int(std::ceil(std::cbrt(double(count))));
    Scene scene = bench ? pyramid(std::atoi(bench)) : is("column") ? column(count) : is("shapes") ? shapes(count, layers, std::getenv("KP_SEED") ? std::atoi(std::getenv("KP_SEED")) : 0) : is("chains") ? chains(count) : is("cars") ? cars(count) : is("forces") ? forces(count) : rain(count, layers, std::getenv("KP_BLAST") ? 30.0f : 0.0f);
    if (const char* lift = std::getenv("KP_LIFT")) liftLayers(scene, float(std::atof(lift)));
    const char* name = bench ? "pyramid" : is("column") || is("shapes") || is("chains") || is("cars") || is("forces") ? kind : "rain";
    CubeSystem::Settings& s = scene.settings;
    if (argc > 3) s.substeps = std::atoi(argv[3]);
    if (argc > 5) s.contactHertz = float(std::atof(argv[5])), s.staticHertz = argc > 6 ? float(std::atof(argv[6])) : 2 * s.contactHertz;
    applyKeys(s);
    try {
        return simulate(scene, name, frames);
    } catch (const std::exception& error) {
        std::printf("отказ: %s\n", error.what());
        return 2;
    }
}
