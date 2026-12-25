// Толчок пробуждения: решётка из 1000 кубов падает на пол с настройками окна (сцена 48: 8 шагов мира за кадр, один подшаг,
// затухание 0,1 1/с, сон 5 см/с за 2 с), куча засыпает, затем все тела будятся. Покоящаяся куча обязана остаться на месте:
// сдвиг тел в кадр пробуждения сравнивается со сдвигом за кадр перед сном (дрожь покоя). Рядом — самый долгий кадр.
//
//   study-wake-jolt [exact|realtime ...]          KP_THREADS — потоков шага
//
// Вторая строка на шаг — удар: башни стоят 2 с, затем взрыв, как ключ окна --blast (центр (0, 2, 0), радиус 1,5 м,
// 1000 Н·с); время кадра до удара и за 2 с после — медиана, 99-й процентиль и наибольшее, мс: «икание» окна — долгие кадры.
//
// Строка на шаг: кадр сна, сдвиг за кадр перед сном (медиана / наибольший), сдвиг за кадр пробуждения и за 30 кадров после,
// самый долгий кадр до сна и кадр пробуждения, мс. Ещё две строки — точки касания башен в покое и после толчка 20 Н·с:
// точек на пару и доля обновлений, где набор точек пары сменился и где мигнул туда-обратно (A → B → A).
#include "../engines/stress/CubeLayout.h"
#include "../../examples/scenes/StepChoice.h"

#include <math/WorkerPool.h>
#include <collision/ContactPair.h>
#include <world/AreaImpulse.h>
#include <world/StepObserver.h>
#include <world/World.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <vector>

using namespace kp;

namespace {

World lattice(StepMethod method) {
    World world;
    world.addBody(Body::box({20, .25, 20}, 0, {0, -.25, 0}));
    const Real a = Real(stress::halfSide);
    stress::forEachCube(true, [&](double x, double y, double z, double, double) { world.addBody(Body::box({a, a, a}, 64, {Real(x), Real(y), Real(z)})); });
    world.method = method, world.sleeping = true;
    world.sleepSpeed = Real(0.05), world.sleepTime = 2;
    world.settings.substeps = 1;
    if (method == StepMethod::Realtime) world.settings.jointHertz = Real(15 * 8);
    for (size_t i = 1; i < world.bodies().size(); ++i) world.body(BodyId(int(i))).linearDamping = world.body(BodyId(int(i))).angularDamping = Real(0.1);
    return world;
}

// Кадр окна — 8 шагов мира по 1/480 с; время кадра, мс.
double frame(World& world) {
    const auto start = std::chrono::steady_clock::now();
    for (int update = 0; update < 8; ++update) world.step(Real(1) / 480);
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

std::vector<Vector3> positions(const World& world) {
    std::vector<Vector3> at;
    for (const Body& body : world.bodies()) at.push_back(body.position);
    return at;
}

// Медиана и наибольший сдвиг тел между двумя снимками, мм.
std::pair<double, double> shift(const std::vector<Vector3>& before, const std::vector<Vector3>& after) {
    std::vector<double> mm;
    for (size_t i = 1; i < before.size(); ++i) mm.push_back(1e3 * double((after[i] - before[i]).length()));
    std::sort(mm.begin(), mm.end());
    return {mm[mm.size() / 2], mm.back()};
}

std::string spread(std::vector<double> ms) {
    std::sort(ms.begin(), ms.end());
    char text[96];
    std::snprintf(text, sizeof text, "%.1f / %.1f / %.1f мс", ms[ms.size() / 2], ms[ms.size() * 99 / 100], ms.back());
    return text;
}

// Время стадий шага, мс: промежуток до сообщения о стадии относится к ней.
struct StageClock : StepObserver {
    std::chrono::steady_clock::time_point last = std::chrono::steady_clock::now();
    std::array<double, 12> ms{};
    void after(StepStage stage, const World&) override {
        const auto now = std::chrono::steady_clock::now();
        ms[size_t(stage)] += std::chrono::duration<double, std::milli>(now - last).count();
        last = now;
    }
};

// Время кадров до удара и после (медиана / 99 % / наибольшее) и стадии самого долгого кадра.
void blast(StepMethod method) {
    World world = lattice(method);
    StageClock clock;
    world.observer = &clock;
    std::vector<double> before, after;
    for (int f = 0; f < 120; ++f) before.push_back(frame(world));
    applyRadialImpulse(world, {0, 2, 0}, Real(1.5), Real(1000));
    std::array<double, 12> slowest{};
    int slowestFrame = -1;
    for (int f = 0; f < 120; ++f) {
        clock.ms = {}, clock.last = std::chrono::steady_clock::now();
        after.push_back(frame(world));
        if (after.back() >= *std::max_element(after.begin(), after.end())) slowest = clock.ms, slowestFrame = f;
    }
    std::printf("%s удар: кадр до %s, после %s\n", titleOf(method), spread({before.begin() + 60, before.end()}).c_str(), spread(after).c_str());
    static const char* names[12] = {"Separation", "Impact", "Forces", "Motion", "Pairs", "Contacts", "WarmStart", "Joints", "Normals", "Recheck", "Friction", "Memory"};
    std::printf("    самый долгий — кадр %d после удара:", slowestFrame);
    for (size_t k = 0; k < 12; ++k)
        if (slowest[k] > 0.5) std::printf(" %s %.1f мс", names[k], slowest[k]);
    std::printf("\n");
}

// Точки касания стоящих башен: сколько точек у пары и как часто набор точек пары (номера черт) меняется от обновления
// к обновлению — «перескоки» опоры. Смотрит кадры 90–120, когда башни уже стоят.
struct PointWatch : StepObserver {
    std::map<std::pair<int, int>, std::vector<std::uint32_t>> last, twoAgo;
    std::vector<int> counts;
    long pairs = 0, changed = 0, flicker = 0;
    bool on = false;
    void after(StepStage stage, const World& world) override {
        if (stage != StepStage::Pairs || !on) return;
        for (const ContactPair& pair : contactPairs(world)) {
            if (!pair.inContact() || pair.manifold.count == 0) continue;
            std::vector<std::uint32_t> ids;
            for (int k = 0; k < pair.manifold.count; ++k) ids.push_back(pair.manifold.points[size_t(k)].id);
            std::sort(ids.begin(), ids.end());
            counts.push_back(pair.manifold.count);
            auto& before = last[{pair.a, pair.b}];
            auto& older = twoAgo[{pair.a, pair.b}];
            if (!before.empty()) ++pairs, changed += before != ids, flicker += before != ids && older == ids;
            older = before, before = ids;
        }
    }
};

void points(StepMethod method, bool push) {
    World world = lattice(method);
    PointWatch watch;
    world.observer = &watch;
    for (int f = 0; f < 150; ++f) {
        // Толчок как мышью: 20 Н·с вбок по кубам у середины одной башни (куб — 1 кг).
        if (push && f == 90) applyDirectedImpulse(world, {0.1875, 2.0, 0.1875}, Real(0.3), Vector3{20, 0, 0});
        watch.on = f >= 90;
        frame(world);
    }
    std::sort(watch.counts.begin(), watch.counts.end());
    const auto above4 = std::count_if(watch.counts.begin(), watch.counts.end(), [](int c) { return c > 4; });
    std::printf("%s %s: точек на пару медиана %d, наибольшее %d, больше четырёх у %.1f %% пар; набор сменился в %.2f %% обновлений, "
                "мигнул туда-обратно в %.2f %%\n",
                titleOf(method), push ? "толчок" : "покой", watch.counts[watch.counts.size() / 2], watch.counts.back(), 100.0 * double(above4) / double(watch.counts.size()),
                100.0 * double(watch.changed) / double(std::max(1L, watch.pairs)), 100.0 * double(watch.flicker) / double(std::max(1L, watch.pairs)));
}

} // namespace

int main(int argc, char** argv) {
    if (const char* threads = std::getenv("KP_THREADS")) WorkerPool::shared().resize(std::atoi(threads));
    std::vector<StepMethod> methods;
    for (int i = 1; i < argc; ++i) methods.push_back(stepMethodOf(argv[i]));
    if (methods.empty()) methods = {StepMethod::Realtime};
    for (const StepMethod method : methods) {
        points(method, false), points(method, true);
        blast(method);
        World world = lattice(method);
        const int dynamic = int(world.bodies().size()) - 1;
        double slowest = 0;
        int asleepAt = -1;
        std::pair<double, double> jitter{0, 0};
        for (int f = 0; f < 60 * 40 && asleepAt < 0; ++f) {
            const auto before = positions(world);
            slowest = std::max(slowest, frame(world));
            if (world.report().asleep == dynamic) asleepAt = f;
            else jitter = shift(before, positions(world));
        }
        if (asleepAt < 0) {
            std::printf("%s: куча не уснула за 40 с, дрожь за кадр %.3f / %.3f мм\n", titleOf(method), jitter.first, jitter.second);
            continue;
        }
        for (int f = 0; f < 30; ++f) frame(world);
        const auto rest = positions(world);
        for (int i = 1; i <= dynamic; ++i) world.wake(BodyId(i));
        const double wakeTime = frame(world);
        const auto jolt = shift(rest, positions(world));
        for (int f = 0; f < 30; ++f) frame(world);
        const auto after = shift(rest, positions(world));
        std::printf("%s: уснула на кадре %d; дрожь перед сном %.3f / %.3f мм; кадр пробуждения %.3f / %.3f мм; за 30 кадров %.3f / %.3f мм; "
                    "долгий кадр %.1f мс, кадр пробуждения %.1f мс\n",
                    titleOf(method), asleepAt, jitter.first, jitter.second, jolt.first, jolt.second, after.first, after.second, slowest, wakeTime);
        std::fflush(stdout);
    }
    return 0;
}
