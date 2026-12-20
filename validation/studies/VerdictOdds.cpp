// Табло вероятностей: доля отказов вердикта сцены стандартного набора по вариантам с малым возмущением скоростей.
// Один прогон хаотичной сцены (куча, чаша) — лотерея; вероятность отказа с 95 % интервалом Уилсона — нет. Вариант 0 —
// сцена как есть, остальные — скорости тел сдвинуты на 1 мм/с (нормальное распределение, зерно — номер варианта), поэтому
// два прогона с разными сборками или ключами сравнимы попарно, вариант к варианту.
//
//   study-verdict-odds [вариантов=16] [K|M ...]      KP_SCENE=ключ — одна сцена; KP_THREADS — потоков шага
//
// Строка на сцену и шаг: отказов из вариантов, интервал, номера отказавших вариантов (для парного сравнения).
#include "../../examples/scenes/StandardScenes.h"

#include <math/WorkerPool.h>

#include <collision/ContactPair.h>

#include <cmath>
#include <map>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

using namespace kp;

namespace {

enum class Step { K, M };

// Настройки шага — те же, что у study-step-modes.
void configure(World& world, Step step) {
    world.realtime = true, world.box3d = step == Step::M, world.sleeping = true;
    world.sleepSpeed = Real(0.05), world.sleepTime = 2;
    world.soft.substeps = 8, world.soft.contactUpdates = 4;
    if (step == Step::M) world.soft.contactHertz = Real(60), world.soft.jointHertz = Real(120);
    // Опыты с настройками касания: KP_SUBSTEPS, KP_UPDATES, KP_HERTZ (Гц), KP_PUSH (м/с), KP_RELAX (проходов расслабления M), KP_IMPACTS (обходов ударов M), KP_ANCHOR (рад, SoftStep::anchorTurn), KP_SUPPORT (SoftStep::supportRatio) поверх настроек выше.
    const auto knob = [](const char* name, auto& value) {
        if (const char* text = std::getenv(name)) value = decltype(value + 0)(std::atof(text));
    };
    knob("KP_SUBSTEPS", world.soft.substeps), knob("KP_UPDATES", world.soft.contactUpdates);
    knob("KP_HERTZ", world.soft.contactHertz), knob("KP_PUSH", world.soft.pushSpeed), knob("KP_RELAX", world.soft.relaxIterations);
    knob("KP_IMPACTS", world.soft.impactSweeps), knob("KP_ANCHOR", world.soft.anchorTurn), knob("KP_SUPPORT", world.soft.supportRatio);
}

World nudged(const World& base, unsigned variant) {
    World world = base;
    if (variant == 0) return world;
    std::mt19937 dice(variant);
    std::normal_distribution<double> kick(0, 1e-3 / std::sqrt(3.0));
    for (size_t i = 0; i < world.bodies().size(); ++i) {
        Body& body = world.body(BodyId(int(i)));
        if (!body.isStatic()) body.linearMomentum += (1 / body.mass.inverseMass) * Vector3{Real(kick(dice)), Real(kick(dice)), Real(kick(dice))};
    }
    return world;
}

// Энергия тела в поле тяжести мира: движения плюс высоты, Дж.
double energyOf(const World& world, const Body& body) {
    return double(kineticEnergyOf(body)) - double(world.gravity.dot(body.position)) / double(body.mass.inverseMass);
}

// KP_BODY=номер: с кем тело касалось за кадр и насколько глубоко (наибольшее перекрытие точки, мм) — печатается в кадр, где
// энергия тела выросла больше KP_RISE.
struct Partners : StepObserver {
    int body = std::getenv("KP_BODY") ? std::atoi(std::getenv("KP_BODY")) : -1;
    std::map<int, std::pair<double, int>> deepest; // соседнее тело → (перекрытие, мм; точек)
    void after(StepStage stage, const World& world) override {
        if (stage != StepStage::Pairs) return;
        for (const ContactPair& pair : contactPairs(world)) {
            if (pair.a != body && pair.b != body) continue;
            auto& [depth, points] = deepest[pair.a == body ? pair.b : pair.a];
            for (int k = 0; k < pair.manifold.count; ++k) depth = std::max(depth, -1e3 * double(pair.manifold.points[size_t(k)].separation));
            points = std::max(points, pair.manifold.count);
        }
    }
};
Partners partners;

// KP_RISE=Дж: кадры, где энергия какого-нибудь тела выросла больше порога, — откуда тело берёт лишнюю энергию.
void traceRise(const World& before, const World& now, int frame) {
    static const double rise = std::getenv("KP_RISE") ? std::atof(std::getenv("KP_RISE")) : 0;
    if (rise <= 0) return;
    double total = 0;
    for (size_t i = 0; i < now.bodies().size(); ++i)
        if (!now.bodies()[i].isStatic()) total += energyOf(now, now.bodies()[i]) - energyOf(before, before.bodies()[i]);
    if (total > rise) std::printf("    кадр %d: энергия мира +%.2f Дж\n", frame, total);
    for (size_t i = 0; i < now.bodies().size(); ++i) {
        const Body& body = now.bodies()[i];
        if (body.isStatic()) continue;
        const double gain = energyOf(now, body) - energyOf(before, before.bodies()[i]);
        if (gain > rise && int(i) == partners.body)
            for (const auto& [other, deep] : partners.deepest)
                std::printf("      касание с телом %d: перекрытие %.1f мм, точек %d\n", other, deep.first, deep.second);
        if (gain > rise)
            std::printf("    кадр %d: тело %zu +%.2f Дж, скорость %.2f м/с, ω %.1f рад/с, центр (%.2f, %.2f, %.2f)\n", frame, i, gain,
                        double(body.linearVelocity().length()), double(body.angularVelocity().length()), double(body.position.x), double(body.position.y),
                        double(body.position.z));
    }
}

bool fails(const StandardScene& scene, Step step, unsigned variant) {
    World world = nudged(scene.build(), variant);
    const World start = world;
    configure(world, step);
    const int frames = int(scene.seconds * 60 + 0.5), check = int(scene.checkAt * 60 + 0.5);
    for (int frame = 1; frame <= frames; ++frame) {
        if (scene.control) scene.control(world, (frame - 1) / 60.0);
        partners.deepest.clear();
        world.observer = partners.body >= 0 ? &partners : nullptr;
        const World before = std::getenv("KP_RISE") ? world : World{};
        world.step(Real(1) / 60);
        if (std::getenv("KP_RISE")) traceRise(before, world, frame);
        if (frame != check) continue;
        const std::string why = scene.verdict(start, world);
        if (!why.empty() && std::getenv("KP_WHY")) std::printf("    вариант %u: %s\n", variant, why.c_str());
        return !why.empty();
    }
    return true;
}

// 95 % интервал Уилсона для доли k из n.
std::pair<double, double> wilson(int k, int n) {
    const double z = 1.959964, p = double(k) / n, d = 1 + z * z / n;
    const double centre = (p + z * z / (2 * n)) / d, half = z * std::sqrt(p * (1 - p) / n + z * z / (4.0 * n * n)) / d;
    return {std::fmax(0, centre - half), std::fmin(1, centre + half)};
}

} // namespace

int main(int argc, char** argv) {
    if (const char* threads = std::getenv("KP_THREADS")) WorkerPool::shared().resize(std::atoi(threads));
    const int variants = argc > 1 ? std::atoi(argv[1]) : 16;
    std::vector<Step> steps;
    for (int i = 2; i < argc; ++i) steps.push_back(std::strcmp(argv[i], "K") == 0 ? Step::K : Step::M);
    if (steps.empty()) steps = {Step::K, Step::M};
    const char* only = std::getenv("KP_SCENE");
    for (const Step step : steps)
        for (const StandardScene& scene : standardScenes()) {
            if (only && std::strcmp(only, scene.key) != 0) continue;
            int failed = 0;
            std::string which;
            const int single = std::getenv("KP_VARIANT") ? std::atoi(std::getenv("KP_VARIANT")) : -1;
            for (int v = 0; v < variants; ++v)
                if (single < 0 || v == single)
                    if (fails(scene, step, unsigned(v))) ++failed, which += " " + std::to_string(v);
            const auto [low, high] = wilson(failed, variants);
            std::printf("%-10s %s  отказов %2d из %d  [%3.0f %%; %3.0f %%] %s\n", scene.key, step == Step::K ? "K" : "M", failed, variants,
                        100 * low, 100 * high, which.c_str());
            std::fflush(stdout);
        }
    return 0;
}
