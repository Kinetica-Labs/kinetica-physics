// gpu-tug — тяга в столбике с тяжёлым верхом: куб в тонну на пяти кубах по килограмму (сцена heavy), кубик 4 или тонну тянут вбок.
// Сила за кадр — одним импульсом, как у мыши окна (mouseImpulse), или силой на весь кадр (F). Трение покоя держит кубик под тонной
// силой до μ m g = 4 905 Н на каждой из двух граней, поэтому слабая тяга не двигает ничего: эталон — точный шаг, 0 мм.
// Допуск записан до правки трения (2026-12-22): уход любого тела вбок за 6 с тяги и 2 с после неё — не больше 5 мм.
// Тяга сильнее трения обязана кубик вырвать: склеенное тело — тоже отказ.
// Запуск: gpu-tug — проверки всех шагов; gpu-tug E|K|M|G тело сила_Н [F] — один опыт с уходом тел по секундам; KP_TOP=кг — другой груз
// сверху; gpu-tug E|K|M|G ratio — уход кубика 4 от тяги в десятую долю трения покоя при грузе 1–1000 кг. KP_DEVICE=cpu — G без карты.

#include "CubeScenes.h"
#include "../../examples/scenes/StandardScenes.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>

using namespace kp;

namespace {

constexpr Real kFrame = Real(1) / 60;
constexpr int kBodies = 7, kPullFrames = 360, kFrames = 480;
constexpr double kAllowed = 5; // мм

struct Tug {
    char step;       // E — точный, K — быстрый, M — как Box3D, G — массовый
    int body;
    double force;    // Н, вдоль x
    bool steady;     // силой на весь кадр, а не импульсом в его начале
    double top = 1000; // груз, кг
};

// Один мир в одном из четырёх шагов.
struct Engine {
    World world;
    gpu::scenes::Scene scene;
    std::unique_ptr<gpu::CubeSystem> mass;

    explicit Engine(char step, double top) { // top — масса груза, кг
        for (const StandardScene& standard : standardScenes())
            if (!std::strcmp(standard.key, "heavy")) world = standard.build();
        world.body(BodyId(6)).mass = Body::box({0.2, 0.2, 0.2}, Real(top / 0.064), {}).mass; // покоится: импульс — ноль при любой массе
        world.method = step == 'E' ? StepMethod::Exact : StepMethod::Realtime;
        if (step != 'G') return;
        scene = gpu::scenes::sceneOf(world);
        scene.settings.substeps = world.settings.substeps, scene.settings.contactHertz = scene.settings.staticHertz = gpu::scenes::kContactHertz;
        scene.settings.dampingRatio = gpu::scenes::kContactDamping;
        mass = gpu::scenes::systemOf(scene);
    }
    Vector3 at(int body) const {
        if (!mass) return world.bodies()[size_t(body)].position;
        const gpu::CubeSystem::State& s = mass->bodies().states()[size_t(body)];
        return {s.position[0], s.position[1], s.position[2]};
    }
    void pull(int index, Vector3 force, bool steady) {
        const Vector3 amount = steady ? force : kFrame * force;
        Body& body = world.body(BodyId(index));
        if (mass) steady ? mass->bodies().applyForce(index, {amount, {}}) : mass->bodies().applyImpulse(index, {amount, {}});
        else steady ? applyForce(body, amount, body.position) : applyImpulse(body, amount, body.position);
    }
    void step() {
        if (mass) mass->step(float(kFrame)), mass->finish();
        else world.step(kFrame);
    }
};

// Наибольший за опыт уход тела вбок, мм; print — уход всех тел раз в секунду.
double largestShift(const Tug& tug, bool print) {
    Engine engine(tug.step, tug.top);
    Vector3 start[kBodies];
    for (int i = 1; i < kBodies; ++i) start[i] = engine.at(i);
    double largest = 0;
    for (int frame = 1; frame <= kFrames; ++frame) {
        if (frame <= kPullFrames) engine.pull(tug.body, {Real(tug.force), 0, 0}, tug.steady);
        engine.step();
        if (print && frame % 60 == 0) std::printf("  %d с:", frame / 60);
        for (int i = 1; i < kBodies; ++i) {
            const Vector3 moved = engine.at(i) - start[i];
            const double aside = 1000 * double(kp::sqrt(moved.x * moved.x + moved.z * moved.z));
            if (!std::isfinite(aside)) return std::nan(""); // сравнение с нечислом ложно: без этого разлёт сошёл бы за покой
            largest = std::max(largest, aside);
            if (print && frame % 60 == 0) std::printf(" %9.3f", 1000 * double(moved.x));
        }
        if (print && frame % 60 == 0) std::printf("\n");
    }
    return largest;
}

const char* nameOf(char step) { return step == 'E' ? "точный" : step == 'K' ? "быстрый" : step == 'M' ? "как Box3D" : "массовый"; }

// Столбик обязан устоять (holds) или отдать кубик.
bool check(const Tug& tug, bool holds) {
    const double shift = largestShift(tug, false);
    const bool passed = holds ? shift <= kAllowed : shift > 100;
    std::printf("%s  %-10s тело %d, %6.0f Н %s: уход %.3f мм, %s\n", passed ? "да  " : "НЕТ ", nameOf(tug.step), tug.body, tug.force, tug.steady ? "силой    " : "импульсом", shift,
                holds ? "допуск 5" : "обязан уйти");
    return passed;
}

} // namespace

int main(int argc, char** argv) {
    const double top = std::getenv("KP_TOP") ? std::atof(std::getenv("KP_TOP")) : 1000;
    if (argc > 3) return std::printf("наибольший уход %.3f мм\n", largestShift({argv[1][0], std::atoi(argv[2]), std::atof(argv[3]), argc > 4, top}, true)), 0;
    if (argc > 2) {
        for (const double kg : {1.0, 3.0, 10.0, 20.0, 50.0, 100.0, 300.0, 1000.0})
            std::printf("%s груз %5.0f кг: импульсом %9.3f мм, силой %9.3f мм\n", nameOf(argv[1][0]), kg, largestShift({argv[1][0], 4, 0.1 * 0.5 * 9.81 * kg, false, kg}, false),
                        largestShift({argv[1][0], 4, 0.1 * 0.5 * 9.81 * kg, true, kg}, false));
        return 0;
    }
    int failed = 0;
    for (const char* step = argc > 1 ? argv[1] : "EKMG"; *step; ++step) {
        for (const double force : {100.0, 490.0})
            for (const bool steady : {false, true}) failed += !check({*step, 4, force, steady}, true);
        failed += !check({*step, 6, 490, false}, true);
        failed += !check({*step, 4, 20000, true}, false);
    }
    std::printf("отказов %d\n", failed);
    return failed ? 1 : 0;
}
