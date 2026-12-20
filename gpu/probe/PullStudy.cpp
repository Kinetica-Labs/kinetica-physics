// gpu-pull — хаос и покой в двух движках: одно тело штатной сцены протаскивают сквозь неё в движке процессора (World, быстрый шаг —
// как окно процессора по умолчанию) и в массовом режиме (CubeSystem: карта или KP_DEVICE=cpu) одним законом, отпускают и ждут,
// пока оба затихнут; сравнивается состояние покоя. Места отдельных тел после хаоса не обязаны совпадать (расхождение в бит
// растёт, как в любой хаотической системе), поэтому сравниваются величины покоя: насколько опустилась куча (потенциальная
// энергия), остаток движения, центр масс, сколько тел сдвинулось, разброс конечных мест.
// Запуск: gpu-pull [ключ_сцены [тело [dx dy dz [секунд_тяги]]]] — по умолчанию pyramid, среднее подвижное тело, на 1 м по x за
// 1 с. Номер тела — в порядке тел сцены (как в окне процессора).
// Закон тяги, одинаковый в обоих: цель — центр тела в начале плюс смещение, пройденное равномерно за секунды тяги, ещё 0,5 с
// цель стоит; импульс в центр раз за кадр J = −s m (v + β (x − цель)) — мягкая связь мыши Box3D (b3MouseJoint: 5 Гц, ζ = 0,7),
// как у окна карты, не больше 50 весов тела за кадр.
// Покой: 0,5 с подряд ни одно подвижное тело не быстрее 1 см/с и 0,1 рад/с; ждём не дольше 20 с после отпускания.
// Шаг: кадр 1/60 с; у обоих подшаги и частота контакта быстрого шага процессора (SoftStep: 8 и 60 Гц), KP_SUBSTEPS и KP_HZ
// меняют у обоих; затухания и сна нет. Приёмы — для опытов: KP_RIGID_PAIRS и KP_SHOCK=1 у массового режима (Settings::rigidPairs,
// shockPropagation), KP_DIRECT_ROWS и KP_WORLD_SHOCK=0 у World (SoftStep::directContactRows, World::shockPropagation). Управление сцены идёт только в World: в массовом режиме его нет — об этом строка.
// KP_POSES=1 — места всех подвижных тел в покое в обоих движках; KP_TRACE_BODY=номер — каждые 0,1 с до 0,5 с после отпускания:
// место тела, его наклон и наклон последнего тела сцены (верх столбика; градусы, плюс — верх назад, к −x) и скольжение по x
// нижней точки тела (центр нижней грани куба 0,4 м) относительно тела под ним (номер на один меньше), м/с. Последняя строка — JSON.

#include "CubeScenes.h"
#include "../../examples/scenes/StandardScenes.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

using namespace kp;

namespace {

constexpr Real kFrame = Real(1) / 60;

// Тяга: тело, его центр в начале, смещение цели; время тяги и отпускания, с.
struct Pull {
    int body;
    Vector3 start, offset;
    Real moving, release;
    Vector3 targetAt(Real t) const { return start + (t < moving ? t / moving : Real(1)) * offset; }
};

// Импульс мягкой связи центра тела (масса 1 / inverseMass, место x, скорость v) к цели за кадр.
Vector3 pullImpulse(Real inverseMass, Vector3 x, Vector3 v, Vector3 target) {
    const Real omega = 2 * Real(3.14159265358979) * 5, zeta = Real(0.7), a1 = 2 * zeta + kFrame * omega, a2 = kFrame * omega * a1;
    const Vector3 j = (-(a2 / (1 + a2)) / inverseMass) * (v + (omega / a1) * (x - target));
    const Real most = 50 * Real(9.81) * kFrame / inverseMass, length = j.length();
    return length > most ? (most / length) * j : j;
}

Vector3 vectorOf(const float v[3]) { return {v[0], v[1], v[2]}; }

// Место, скорость и вращение подвижного тела в одном движке — то, что нужно итогу.
struct Motion {
    Vector3 position, velocity, spin;
    Quaternion orientation;
};

// Оба движка одной сцены.
struct Engines {
    World world;
    gpu::scenes::Scene scene;
    std::unique_ptr<gpu::CubeSystem> mass;
    void (*control)(World&, double);
    Motion worldAt(int body) const {
        const Body& b = world.bodies()[size_t(body)];
        return {b.position, b.linearVelocity(), b.angularVelocity(), b.orientation};
    }
    Motion massAt(int body) const {
        const gpu::CubeSystem::State& s = mass->bodies().states()[size_t(body)];
        return {vectorOf(s.position), vectorOf(s.velocity), vectorOf(s.spin), {s.orientation[0], s.orientation[1], s.orientation[2], s.orientation[3]}};
    }
};

const StandardScene& sceneNamed(const char* key) {
    for (const StandardScene& scene : standardScenes())
        if (std::strcmp(scene.key, key) == 0) return scene;
    throw std::runtime_error(std::string("нет штатной сцены ") + key);
}

Engines enginesOf(const StandardScene& shown) {
    Engines e{shown.build(), {}, nullptr, shown.control};
    e.world.realtime = true;
    if (const char* n = std::getenv("KP_SUBSTEPS")) e.world.soft.substeps = std::atoi(n);
    if (const char* hz = std::getenv("KP_HZ")) e.world.soft.contactHertz = Real(std::atof(hz));
    if (const char* rows = std::getenv("KP_DIRECT_ROWS")) e.world.soft.directContactRows = std::atoi(rows);
    if (const char* shock = std::getenv("KP_WORLD_SHOCK")) e.world.shockPropagation = std::atoi(shock) != 0;
    e.scene = gpu::scenes::sceneOf(e.world);
    gpu::CubeSystem::Settings& s = e.scene.settings;
    s.substeps = e.world.soft.substeps, s.contactHertz = s.staticHertz = float(e.world.soft.contactHertz), s.dampingRatio = float(e.world.soft.contactDamping);
    s.damping = 0, s.shockPropagation = std::getenv("KP_SHOCK") != nullptr;
    if (const char* rigid = std::getenv("KP_RIGID_PAIRS")) s.rigidPairs = std::atoi(rigid);
    e.mass = gpu::scenes::systemOf(e.scene);
    return e;
}

// Кадр обоих: тяга (до отпускания), управление сцены (только World), шаг.
void frame(Engines& e, const Pull& pull, Real t) {
    if (t < pull.release) {
        Body& held = e.world.body(BodyId(pull.body));
        applyImpulse(held, pullImpulse(held.mass.inverseMass, held.position, held.linearVelocity(), pull.targetAt(t)), held.position);
        const Motion m = e.massAt(pull.body);
        e.mass->bodies().applyImpulse(pull.body, {pullImpulse(held.mass.inverseMass, m.position, m.velocity, pull.targetAt(t)), {}});
    }
    if (e.control) e.control(e.world, double(t));
    e.world.step(kFrame), e.mass->step(float(kFrame));
}

// Энергия подвижного тела над началом: m g (y − y₀) + ½ m v² + ½ ω·I ω (I — главные моменты тела сцены в его осях), Дж.
struct Energy {
    double potential = 0, kinetic = 0;
};

Energy energyOf(const Body& body, const Motion& m, Real startHeight) {
    const Vector3 w = m.orientation.rotateInverse(m.spin), inverse = body.mass.inverseInertia;
    const auto turn = [](Real omega, Real inverseMoment) { return inverseMoment > 0 ? double(omega * omega / inverseMoment) : 0.0; };
    const double mass = 1 / double(body.mass.inverseMass);
    return {mass * 9.81 * double(m.position.y - startHeight),
            0.5 * mass * double(m.velocity.dot(m.velocity)) + 0.5 * (turn(w.x, inverse.x) + turn(w.y, inverse.y) + turn(w.z, inverse.z))};
}

bool resting(const Motion& m) { return m.velocity.length() < Real(0.01) && m.spin.length() < Real(0.1); }

// Итог одного движка в покое.
struct Rest {
    Energy energy;
    Vector3 centre;
    int moved = 0;
    double restAt = -1; // с от отпускания; −1 — не затих
    bool finite = true;
};

template <class At>
Rest restOf(const Engines& e, const std::vector<int>& moving, const std::vector<Vector3>& start, At at) {
    Rest r;
    double total = 0;
    for (size_t k = 0; k < moving.size(); ++k) {
        const Body& body = e.world.bodies()[size_t(moving[k])];
        const Motion m = at(moving[k]);
        const Energy one = energyOf(body, m, start[k].y);
        const double mass = 1 / double(body.mass.inverseMass);
        r.energy.potential += one.potential, r.energy.kinetic += one.kinetic, total += mass, r.centre += Real(mass) * m.position;
        r.moved += (m.position - start[k]).length() > Real(0.02);
        r.finite = r.finite && std::isfinite(one.potential) && std::isfinite(one.kinetic);
    }
    r.centre = Real(1 / total) * r.centre;
    return r;
}

// Расхождение конечных мест: медиана и наибольшее, м; тела, ушедшие дальше 5 см только в одном движке.
struct Gaps {
    double median = 0, largest = 0;
    std::vector<int> onlyWorld, onlyMass;
};

Gaps gapsOf(const Engines& e, const std::vector<int>& moving, const std::vector<Vector3>& start) {
    Gaps g;
    std::vector<double> gaps;
    for (size_t k = 0; k < moving.size(); ++k) {
        const Vector3 w = e.worldAt(moving[k]).position, m = e.massAt(moving[k]).position;
        const bool farWorld = (w - start[k]).length() > Real(0.05), farMass = (m - start[k]).length() > Real(0.05);
        gaps.push_back(double((w - m).length()));
        if (farWorld && !farMass) g.onlyWorld.push_back(moving[k]);
        if (farMass && !farWorld) g.onlyMass.push_back(moving[k]);
    }
    std::sort(gaps.begin(), gaps.end());
    g.median = gaps[gaps.size() / 2], g.largest = gaps.back();
    return g;
}

std::string listOf(const std::vector<int>& bodies) {
    std::string text;
    for (size_t k = 0; k < bodies.size() && k < 12; ++k) text += (k ? "," : "") + std::to_string(bodies[k]);
    return text + (bodies.size() > 12 ? ",…" : "");
}

void printRest(const char* name, const Rest& r) {
    std::printf("  %-16s покой через %5.2f с; потенциальная энергия %+9.3f Дж, движения осталось %.5f Дж; центр масс (%.3f %.3f %.3f); "
                "сдвинулись > 2 см: %d%s\n",
                name, r.restAt, r.energy.potential, r.energy.kinetic, double(r.centre.x), double(r.centre.y), double(r.centre.z), r.moved,
                r.finite ? "" : "; ЕСТЬ НЕЧИСЛА");
}

void report(const char* key, const Engines& e, const Pull& pull, size_t count, const Rest& w, const Rest& m, const Gaps& g) {
    std::printf("покой (подвижных тел %zu):\n", count);
    printRest("процессор", w), printRest("массовый режим", m);
    std::printf("  разница: потенциальная энергия %+.3f Дж (%.1f %% от процессора), центр масс %.1f мм\n", m.energy.potential - w.energy.potential,
                w.energy.potential != 0 ? 100 * (m.energy.potential - w.energy.potential) / std::fabs(w.energy.potential) : 0.0, 1000 * double((m.centre - w.centre).length()));
    std::printf("  конечные места тел: расхождение медиана %.1f мм, наибольшее %.1f мм; дальше 5 см только у процессора [%s], только у массового [%s]\n",
                1000 * g.median, 1000 * g.largest, listOf(g.onlyWorld).c_str(), listOf(g.onlyMass).c_str());
    std::printf("{\"study\":\"pull\",\"scene\":\"%s\",\"device\":\"%s\",\"body\":%d,\"offset\":[%g,%g,%g],\"substeps\":%d,\"hertz\":%g,\"bodies\":%zu,"
                "\"rest_world_s\":%.2f,\"rest_mass_s\":%.2f,\"potential_world_j\":%.4f,\"potential_mass_j\":%.4f,\"kinetic_world_j\":%.6f,\"kinetic_mass_j\":%.6f,"
                "\"centre_gap_mm\":%.2f,\"moved_world\":%d,\"moved_mass\":%d,\"median_gap_mm\":%.2f,\"largest_gap_mm\":%.2f,\"only_world\":%zu,\"only_mass\":%zu,"
                "\"finite\":%s}\n",
                key, e.mass->deviceName().c_str(), pull.body, double(pull.offset.x), double(pull.offset.y), double(pull.offset.z), e.world.soft.substeps,
                double(e.world.soft.contactHertz), count, w.restAt, m.restAt, w.energy.potential, m.energy.potential, w.energy.kinetic, m.energy.kinetic,
                1000 * double((m.centre - w.centre).length()), w.moved, m.moved, 1000 * g.median, 1000 * g.largest, g.onlyWorld.size(), g.onlyMass.size(),
                w.finite && m.finite ? "true" : "false");
}

void printPoses(const Engines& e, const std::vector<int>& moving) {
    if (!std::getenv("KP_POSES")) return;
    for (int body : moving) {
        const Vector3 w = e.worldAt(body).position, m = e.massAt(body).position;
        std::printf("  тело %3d  процессор (%7.3f %7.3f %7.3f)  массовый (%7.3f %7.3f %7.3f)\n", body, double(w.x), double(w.y), double(w.z), double(m.x), double(m.y), double(m.z));
    }
}

// Наклон тела вокруг z, градусы: плюс — его верх ушёл назад, к −x.
double leanOf(const Motion& m) {
    const Vector3 up = m.orientation.rotate({0, 1, 0});
    return std::atan2(-double(up.x), double(up.y)) * 57.29577951308232;
}

// Скорость по x нижней точки тела (центр нижней грани куба 0,4 м) относительно тела под ним, м/с: плюс — тело обгоняет опору.
double slipOf(const Motion& body, const Motion& support) {
    const Vector3 point = body.position + body.orientation.rotate({0, Real(-0.2), 0});
    const Vector3 own = body.velocity + body.spin.cross(point - body.position), under = support.velocity + support.spin.cross(point - support.position);
    return double(own.x - under.x);
}

void traceColumn(const Engines& e, int body, int top, double t) {
    const Motion w = e.worldAt(body), m = e.massAt(body);
    std::printf("  след %4.1f с  процессор x %6.3f наклон %6.1f° верх %6.1f° скольжение %+6.3f  массовый x %6.3f наклон %6.1f° верх %6.1f° скольжение %+6.3f\n", t,
                double(w.position.x), leanOf(w), leanOf(e.worldAt(top)), slipOf(w, e.worldAt(body - 1)), double(m.position.x), leanOf(m), leanOf(e.massAt(top)),
                slipOf(m, e.massAt(body - 1)));
}

// Тянет и отпускает; после отпускания шагает, пока оба движка не простоят в покое 0,5 с (или 20 с). Время покоя — в restAt.
void runUntilRest(Engines& e, const Pull& pull, const std::vector<int>& moving, double& restWorld, double& restMass) {
    const int still = 30, most = int((pull.release + 20) / kFrame);
    int quietWorld = 0, quietMass = 0;
    for (int n = 0; n < most && (quietWorld < still || quietMass < still); ++n) {
        const Real t = Real(n) * kFrame;
        frame(e, pull, t);
        if (const char* traced = std::getenv("KP_TRACE_BODY"); traced && (n + 1) % 6 == 0 && t < pull.release + Real(0.5))
            traceColumn(e, std::atoi(traced), moving.back(), double(t + kFrame));
        if (t < pull.release) continue;
        bool w = true, m = true;
        for (int body : moving) w = w && resting(e.worldAt(body)), m = m && resting(e.massAt(body));
        quietWorld = w ? quietWorld + 1 : 0, quietMass = m ? quietMass + 1 : 0;
        if (quietWorld == still && restWorld < 0) restWorld = double(t - pull.release) - 0.5;
        if (quietMass == still && restMass < 0) restMass = double(t - pull.release) - 0.5;
        if ((n + 1) % 60 == 0 && t < pull.release + 3)
            std::printf("  %4.1f с  тянутое тело: процессор y %.3f, массовый y %.3f\n", double(t), double(e.worldAt(pull.body).position.y), double(e.massAt(pull.body).position.y));
    }
}

int run(int argc, char** argv) {
    const char* key = argc > 1 ? argv[1] : "pyramid";
    const StandardScene& shown = sceneNamed(key);
    Engines e = enginesOf(shown);
    std::vector<int> moving;
    std::vector<Vector3> start;
    for (size_t i = 0; i < e.world.bodies().size(); ++i)
        if (!e.world.bodies()[i].isStatic()) moving.push_back(int(i)), start.push_back(e.world.bodies()[i].position);
    if (moving.empty()) throw std::runtime_error("в сцене нет подвижных тел");
    const int body = argc > 2 ? std::atoi(argv[2]) : moving[moving.size() / 2];
    if (body < 0 || size_t(body) >= e.world.bodies().size() || e.world.bodies()[size_t(body)].isStatic()) throw std::runtime_error("тянуть можно только тело с массой");
    const Vector3 offset = argc > 5 ? Vector3{std::atof(argv[3]), std::atof(argv[4]), std::atof(argv[5])} : Vector3{1, 0, 0};
    const Real moveFor = argc > 6 ? Real(std::atof(argv[6])) : 1;
    const Pull pull{body, e.worldAt(body).position, offset, moveFor, moveFor + Real(0.5)};
    std::printf("сцена %s («%s»), тело %d, подвижных %zu, смещение (%g, %g, %g) м за %g с; %s; %d подшагов, %g Гц\n", key, shown.title, body, moving.size(),
                double(offset.x), double(offset.y), double(offset.z), double(moveFor), e.mass->deviceName().c_str(), e.world.soft.substeps, double(e.world.soft.contactHertz));
    if (shown.control) std::printf("у сцены есть управление — оно идёт только в движке процессора\n");
    double restWorld = -1, restMass = -1;
    runUntilRest(e, pull, moving, restWorld, restMass);
    Rest w = restOf(e, moving, start, [&](int b) { return e.worldAt(b); }), m = restOf(e, moving, start, [&](int b) { return e.massAt(b); });
    w.restAt = restWorld, m.restAt = restMass;
    printPoses(e, moving);
    report(key, e, pull, moving.size(), w, m, gapsOf(e, moving, start));
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    try {
        return run(argc, argv);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "gpu-pull: %s\n", error.what());
        return 1;
    }
}
