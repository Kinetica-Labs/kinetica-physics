// Симметрии мира: шаг обязан коммутировать с поворотом и сдвигом всей сцены вместе с тяжестью (SE(3)) и с перенумерацией
// тел (S(n)): step(g·мир) = g·step(мир). Для каждой сцены стандартного набора и каждого шага — по variants случайных g:
// расхождение тел после frames кадров, возвращённых обратно через g⁻¹, мм и градусы. Рядом — фон хаоса: тот же мир со
// скоростями тел, сдвинутыми на 1 мм/с. Сцена покоя обязана совпасть до миллиметров; сцена с ударами — разойтись не
// больше фона, иначе у шага есть выделенное направление или зависимость от порядка обхода.
//
//   study-equivariance [кадров=120] [вариантов=8] [exact|K|M ...]      KP_SCENE=ключ — одна сцена; KP_THREADS — потоков шага
//
// Сцены с управлением извне (control) пропускаются: их управление записано в мировых осях. Перенумерация — только у
// сцен без сочленений (сочленения ссылаются на номера тел).
#include "../../examples/scenes/StandardScenes.h"

#include <math/WorkerPool.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <numeric>
#include <random>
#include <string>
#include <vector>

using namespace kp;

namespace {

enum class Mode { exact, K, M };
const char* name(Mode mode) { return mode == Mode::exact ? "точный" : mode == Mode::K ? "K" : "M"; }

void configure(World& world, Mode mode) {
    world.realtime = mode != Mode::exact, world.box3d = mode == Mode::M, world.sleeping = false;
    world.soft.substeps = 8, world.soft.contactUpdates = 4;
    if (mode == Mode::M) world.soft.contactHertz = Real(60), world.soft.jointHertz = Real(120);
}

// g: поворот rotation, затем сдвиг shift; order[s] — какое тело исходного мира стоит на месте s.
struct Motion {
    Quaternion rotation{1, 0, 0, 0};
    Vector3 shift;
    std::vector<int> order;
};

World transformed(const World& world, const Motion& g) {
    World copy = world;
    copy.gravity = g.rotation.rotate(world.gravity);
    for (size_t s = 0; s < g.order.size(); ++s) {
        Body body = world.bodies()[size_t(g.order[s])];
        body.position = g.rotation.rotate(body.position) + g.shift;
        body.orientation = (g.rotation * body.orientation).unit();
        body.linearMomentum = g.rotation.rotate(body.linearMomentum), body.angularMomentum = g.rotation.rotate(body.angularMomentum);
        body.drivenVelocity = g.rotation.rotate(body.drivenVelocity), body.drivenSpin = g.rotation.rotate(body.drivenSpin);
        copy.body(BodyId(int(s))) = body;
    }
    return copy;
}

struct Gap { double millimetres = 0, degrees = 0; };

// Наибольшее расхождение тел мира moved, возвращённых через g⁻¹, с телами мира plain.
Gap compare(const World& plain, const World& moved, const Motion& g) {
    Gap gap;
    for (size_t s = 0; s < g.order.size(); ++s) {
        const Body& a = plain.bodies()[size_t(g.order[s])];
        const Body& b = moved.bodies()[s];
        const Vector3 back = g.rotation.rotateInverse(b.position - g.shift);
        const Quaternion turn = g.rotation.conjugate() * b.orientation;
        const double dot = std::fabs(double(turn.w * a.orientation.w + turn.x * a.orientation.x + turn.y * a.orientation.y + turn.z * a.orientation.z));
        gap.millimetres = std::max(gap.millimetres, 1e3 * double((back - a.position).length()));
        gap.degrees = std::max(gap.degrees, 2 * std::acos(std::min(1.0, dot)) * 180 / 3.14159265358979323846);
    }
    return gap;
}

World run(World world, Mode mode, int frames) {
    configure(world, mode);
    for (int frame = 0; frame < frames; ++frame) world.step(Real(1) / 60);
    return world;
}

Quaternion randomTurn(std::mt19937& dice) {
    std::uniform_real_distribution<double> u(0, 1);
    const double u1 = u(dice), u2 = 2 * 3.14159265358979323846 * u(dice), u3 = 2 * 3.14159265358979323846 * u(dice);
    const double a = std::sqrt(1 - u1), b = std::sqrt(u1);
    return Quaternion{Real(b * std::cos(u3)), Real(a * std::sin(u2)), Real(a * std::cos(u2)), Real(b * std::sin(u3))}.unit();
}

struct Spread {
    std::vector<double> mm, deg;
    void add(Gap gap) { mm.push_back(gap.millimetres), deg.push_back(gap.degrees); }
    std::string text() const {
        if (mm.empty()) return "      —      ";
        std::vector<double> m = mm;
        std::sort(m.begin(), m.end());
        char line[96];
        std::snprintf(line, sizeof line, "%8.3f / %8.3f мм, %6.2f°", m[m.size() / 2], m.back(), *std::max_element(deg.begin(), deg.end()));
        return line;
    }
};

} // namespace

int main(int argc, char** argv) {
    if (const char* threads = std::getenv("KP_THREADS")) WorkerPool::shared().resize(std::atoi(threads));
    const int frames = argc > 1 ? std::atoi(argv[1]) : 120, variants = argc > 2 ? std::atoi(argv[2]) : 8;
    std::vector<Mode> modes;
    for (int i = 3; i < argc; ++i) modes.push_back(std::strcmp(argv[i], "exact") == 0 ? Mode::exact : std::strcmp(argv[i], "K") == 0 ? Mode::K : Mode::M);
    if (modes.empty()) modes = {Mode::exact, Mode::K, Mode::M};
    const char* only = std::getenv("KP_SCENE");
    std::printf("кадров %d, вариантов %d; столбцы — медиана / наибольшее расхождение тел и наибольший угол\n", frames, variants);
    std::printf("%-10s %-6s  %-32s %-32s %-32s\n", "сцена", "шаг", "поворот и сдвиг мира", "перенумерация тел", "фон хаоса (1 мм/с)");
    for (const StandardScene& scene : standardScenes()) {
        if (scene.control || (only && std::strcmp(only, scene.key) != 0)) continue;
        const World base = scene.build();
        const size_t n = base.bodies().size();
        std::vector<int> identity(n);
        std::iota(identity.begin(), identity.end(), 0);
        for (const Mode mode : modes) {
            std::mt19937 dice(2026);
            const World plain = run(base, mode, frames);
            Spread turned, shuffled, chaos;
            for (int v = 0; v < variants; ++v) {
                std::uniform_real_distribution<double> metres(-10, 10);
                const Motion g{randomTurn(dice), {Real(metres(dice)), Real(metres(dice)), Real(metres(dice))}, identity};
                turned.add(compare(plain, run(transformed(base, g), mode, frames), g));
                if (base.joints().empty()) {
                    Motion p{{1, 0, 0, 0}, {}, identity};
                    std::shuffle(p.order.begin(), p.order.end(), dice);
                    shuffled.add(compare(plain, run(transformed(base, p), mode, frames), p));
                }
                World nudged = base;
                std::normal_distribution<double> kick(0, 1e-3 / std::sqrt(3.0));
                for (size_t i = 0; i < n; ++i) {
                    Body& body = nudged.body(BodyId(int(i)));
                    if (!body.isStatic()) body.linearMomentum += (1 / body.mass.inverseMass) * Vector3{Real(kick(dice)), Real(kick(dice)), Real(kick(dice))};
                }
                const Motion none{{1, 0, 0, 0}, {}, identity};
                chaos.add(compare(plain, run(nudged, mode, frames), none));
            }
            std::printf("%-10s %-6s  %-32s %-32s %-32s\n", scene.key, name(mode), turned.text().c_str(), shuffled.text().c_str(), chaos.text().c_str());
            std::fflush(stdout);
        }
    }
    return 0;
}
