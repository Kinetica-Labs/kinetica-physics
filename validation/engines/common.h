// Одни и те же сцены для разных движков. Программа движка только строит мир сцены и шагает;
// варианты сцены, подсчёт итогов и строка JSON для журнала табло — здесь.
//
// Статистика: стопка хаотична — сдвиг куба на доли миллиметра меняет итог, поэтому каждая сцена
// идёт в kVariants вариантах. Вариант 0 — сцена как описана; остальные — малые возмущения,
// одинаковые для всех движков (сравнение идёт парами по номеру варианта):
// плотность каждого тела ±1 %; в сценах без сочленений ещё слой тел (тела на одной высоте)
// сдвинут вбок до ±0,5 мм, приподнят над нижним до 0,5 мм, а одиночное в слое тело повёрнуто
// вокруг вертикали до ±0,2°. Начальных перекрытий возмущения не создают.
#pragma once
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

struct V3 { double x = 0, y = 0, z = 0; };
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(double s, V3 a) { return {s * a.x, s * a.y, s * a.z}; }
inline double dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double len(V3 a) { return std::sqrt(dot(a, a)); }
struct Q { double w = 1, x = 0, y = 0, z = 0; };
inline V3 rotate(Q q, V3 v) { const V3 u{q.x, q.y, q.z}; return v + 2 * cross(u, cross(u, v) + q.w * v); }
inline V3 unrotate(Q q, V3 v) { return rotate({q.w, -q.x, -q.y, -q.z}, v); }
inline Q aboutZ(double a) { return {std::cos(a / 2), 0, 0, std::sin(a / 2)}; }
inline Q aboutY(double a) { return {std::cos(a / 2), 0, std::sin(a / 2), 0}; }

// density 0 — неподвижное, а со скоростью — ведомое: идёт с ней, сил не слушается (led). hulls или balls не пусто — тело составное: выпуклые
// оболочки по точкам и шары (центр, радиус) в осях тела (начало — at, поворот — turn), half тогда не берётся. friction и restitution —
// трение и отскок тела.
struct BoxSpec {
    V3 half, at;
    double density = 1000;
    Q turn;
    V3 velocity;
    std::vector<std::vector<V3>> hulls;
    std::vector<std::pair<V3, double>> balls;
    double friction = 0.5, restitution = 0;
    int group = 0; // тела одной положительной группы друг с другом не сталкиваются (CollisionFilter::group; у Box3D groupIndex = −group)
};
inline bool compound(const BoxSpec& b) { return !b.hulls.empty() || !b.balls.empty(); }
// Сочленение: шарнир вокруг axis, жёсткое, ползун вдоль axis или шаровое (ось — в мире, в начале сцены). Привод по свободе держит скорость
// speed тела b относительно a, рад/с или м/с, моментом или силой до strength, Н·м или Н (0 — привода нет); пределы хода
// lower…upper, рад или м, действуют при lower < upper.
enum class Link { Hinge, Weld, Slider, Ball };
struct JointSpec { int a, b; V3 anchor; Link link; V3 axis{0, 0, 1}; double speed = 0, strength = 0, lower = 0, upper = 0; };
// settle — с какой секунды сцена обязана стоять: с неё меряется дрожь.
// Сила в центре масс и момент, мир, Н и Н·м: прикладываются телу body перед каждым шагом, всю сцену.
struct PushSpec { int body; V3 force, torque; };
struct SceneSpec { const char* key; const char* name; std::vector<BoxSpec> boxes; std::vector<JointSpec> joints; double seconds; bool pendulum = false; double settle = 1;
                   std::vector<PushSpec> pushes; };
inline bool led(const BoxSpec& b) { return b.density == 0 && (b.velocity.x != 0 || b.velocity.y != 0 || b.velocity.z != 0); }
struct State { V3 at; Q turn; V3 v, w; bool asleep = false; };

constexpr int kVariants = 16;
constexpr double kScenePi = 3.14159265358979323846;
constexpr double kGravity = 9.81, kWallBudget = 20; // м/с²; с настоящего времени на прогон

inline double massOf(const BoxSpec& b) { return 8 * b.density * b.half.x * b.half.y * b.half.z; }
// Тяжесть сцены, м/с²: GRAVITY в окружении (0 — замкнутая система для проверки инвариантов), иначе земная.
inline double gravity() {
    const char* g = std::getenv("GRAVITY");
    return g ? std::atof(g) : kGravity;
}
// Момент импульса бруска вокруг его центра, мир: R I Rᵀ ω.
inline V3 spinMomentum(const BoxSpec& b, const State& s) {
    const double m = massOf(b);
    const V3 h = b.half, I{m * (h.y * h.y + h.z * h.z) / 3, m * (h.x * h.x + h.z * h.z) / 3, m * (h.x * h.x + h.y * h.y) / 3}, w = unrotate(s.turn, s.w);
    return rotate(s.turn, {I.x * w.x, I.y * w.y, I.z * w.z});
}
inline double energy(const SceneSpec& s, const std::vector<State>& st) {
    double e = 0;
    for (size_t i = 0; i < s.boxes.size(); ++i) {
        const BoxSpec& b = s.boxes[i];
        if (b.density == 0) continue;
        const double m = massOf(b);
        e += 0.5 * m * dot(st[i].v, st[i].v) + 0.5 * dot(st[i].w, spinMomentum(b, st[i])) + m * gravity() * st[i].at.y;
    }
    return e;
}
// Инварианты замкнутой системы подвижных тел: импульс P = Σ m v и момент импульса вокруг начала L = Σ (x × m v + R I Rᵀ ω).
// Внутренние силы (контакты) их не меняют; меняют тяжесть и неподвижные тела.
struct Invariants { V3 momentum, angular; };
inline Invariants invariants(const SceneSpec& s, const std::vector<State>& st) {
    Invariants total;
    for (size_t i = 0; i < s.boxes.size(); ++i) {
        if (s.boxes[i].density == 0) continue;
        const V3 p = massOf(s.boxes[i]) * st[i].v;
        total.momentum = total.momentum + p, total.angular = total.angular + cross(st[i].at, p) + spinMomentum(s.boxes[i], st[i]);
    }
    return total;
}
inline double gapOf(const SceneSpec& s, const JointSpec& j, const std::vector<State>& st) {
    const BoxSpec &a = s.boxes[size_t(j.a)], &b = s.boxes[size_t(j.b)];
    const V3 la = unrotate(a.turn, j.anchor - a.at), lb = unrotate(b.turn, j.anchor - b.at);
    const V3 apart = st[size_t(j.a)].at + rotate(st[size_t(j.a)].turn, la) - st[size_t(j.b)].at - rotate(st[size_t(j.b)].turn, lb);
    if (j.link != Link::Slider) return len(apart);
    const V3 axis = rotate(st[size_t(j.a)].turn, unrotate(a.turn, j.axis)); // ход ползуна вдоль оси — не разрыв
    return len(apart - dot(apart, axis) * axis);
}

inline double jointGap(const SceneSpec& s, const std::vector<State>& st) {
    double gap = 0;
    for (const JointSpec& j : s.joints) gap = std::max(gap, gapOf(s, j, st));
    return gap;
}

// Глубина перекрытия двух брусков по разделяющим осям (SAT): наименьшее перекрытие проекций по 15
// осям — 3 + 3 оси граней и 9 произведений рёбер; 0, если хоть одна ось разделяет. Для брусков это
// наименьший сдвиг, разводящий их; почти параллельные рёбра дают ось с шумом, но перекрытие по
// любой оси не меньше настоящего, так что минимум не врёт вниз.
inline double penetration(const BoxSpec& a, const State& sa, const BoxSpec& b, const State& sb) {
    const V3 t = sb.at - sa.at;
    if (len(t) > len(a.half) + len(b.half)) return 0;
    const V3 unit[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const double ha[3] = {a.half.x, a.half.y, a.half.z}, hb[3] = {b.half.x, b.half.y, b.half.z};
    V3 ea[3], eb[3];
    for (int i = 0; i < 3; ++i) ea[i] = rotate(sa.turn, unit[i]), eb[i] = rotate(sb.turn, unit[i]);
    double depth = 1e300;
    const auto along = [&](V3 axis) {
        if (len(axis) < 1e-6) return; // параллельные рёбра: ось не определена, её заменяет ось грани
        axis = (1 / len(axis)) * axis;
        double overlap = -std::fabs(dot(t, axis));
        for (int i = 0; i < 3; ++i) overlap += ha[i] * std::fabs(dot(ea[i], axis)) + hb[i] * std::fabs(dot(eb[i], axis));
        depth = std::min(depth, overlap);
    };
    for (int i = 0; i < 3; ++i) {
        along(ea[i]), along(eb[i]);
        for (int j = 0; j < 3; ++j) along(cross(ea[i], eb[j]));
    }
    return std::max(depth, 0.0);
}
// Наибольшее перекрытие пар тел сцены. Только в сценах без сочленений: соседние звенья сочленения
// касаются друг друга по замыслу.
inline double deepestOverlap(const SceneSpec& s, const std::vector<State>& st) {
    double deepest = 0;
    for (size_t i = 0; i < s.boxes.size(); ++i)
        for (size_t j = i + 1; j < s.boxes.size(); ++j)
            if (s.boxes[i].density != 0 || s.boxes[j].density != 0) deepest = std::max(deepest, penetration(s.boxes[i], st[i], s.boxes[j], st[j]));
    return deepest;
}

// Брусок с полуразмерами (d, hy) на шарнире в торце: θ'' = −g sin θ / (I/(m d)), I/(m d) = (d² + hy²)/(3d) + d.
// Рунге — Кутта с шагом 10 мкс: ошибка много меньше 1e-6 рад.
inline double pendulumAngle(double release, double d, double hy, double time) {
    const double k = kGravity / ((d * d + hy * hy) / (3 * d) + d), dt = 1e-5;
    double angle = release, speed = 0;
    for (double at = 0; at < time - dt / 2; at += dt) {
        const double a1 = -k * std::sin(angle), v2 = speed + dt / 2 * a1, a2 = -k * std::sin(angle + dt / 2 * speed);
        const double v3 = speed + dt / 2 * a2, a3 = -k * std::sin(angle + dt / 2 * v2), v4 = speed + dt * a3, a4 = -k * std::sin(angle + dt * v3);
        angle += dt / 6 * (speed + 2 * v2 + 2 * v3 + v4), speed += dt / 6 * (a1 + 2 * a2 + 2 * a3 + a4);
    }
    return angle;
}

inline std::vector<SceneSpec> scenes() {
    const BoxSpec floor{{5, 0.5, 5}, {0, -0.5, 0}, 0};
    const V3 pivot{0, 3, 0}, cube{0.2, 0.2, 0.2}, bar{0.1, 0.03, 0.03};
    std::vector<SceneSpec> all;
    SceneSpec stack{"stack10", "стопка из 10 кубов", {floor}, {}, 5};
    for (int k = 0; k < 10; ++k) stack.boxes.push_back({cube, {0, 0.2 + 0.4 * k, 0}});
    all.push_back(stack);
    SceneSpec pyramid{"pyramid55", "пирамида из 55 кубов", {floor}, {}, 5};
    for (int row = 0; row < 10; ++row)
        for (int k = 0; k < 10 - row; ++k) pyramid.boxes.push_back({cube, {0.4 * (k - (9 - row) / 2.0), 0.2 + 0.4 * row, 0}});
    all.push_back(pyramid);
    // Осыпь: из пирамиды 36 в начале выбит вбок куб нижнего ряда, часть кубов падает; к пятой
    // секунде груда обязана стоять (дрожь и мигание сна — docs/experiments/40-sleep-flicker.md).
    SceneSpec rubble{"rubble36", "осыпь: из пирамиды 36 выбит куб нижнего ряда", {floor}, {}, 8, false, 5};
    for (int row = 0; row < 8; ++row)
        for (int k = 0; k < 8 - row; ++k) rubble.boxes.push_back({cube, {0.4 * k + 0.2 * row - 1.4, 0.2 + 0.4 * row, 0}, 1000, {}, row == 0 && k == 3 ? V3{0, 0, 3} : V3{}});
    all.push_back(rubble);
    // Два куба с зазором 1 мм: больше касания (0,1 мм), меньше пути за кадр (≈ 3 мм) — пара, которая
    // засыпала двумя островами и будила друг друга по кругу (docs/experiments/40-sleep-flicker.md).
    // Правый падает с 5 мм и успокаивается позже левого: цикл начинается, когда соседи засыпают врозь.
    // Тело в теле: куб на 10 см в полу и куб на 10 см в соседнем кубе. Выталкивание обязано
    // развести их без вылета: тело не поднимается выше своего итогового положения (overshoot_mm).
    all.push_back({"overlap", "тело в теле: вдавлены на 10 см", {floor, {cube, {-1, 0.1, 0}}, {cube, {1, 0.2, 0}}, {cube, {1, 0.5, 0}}}, {}, 3, false, 1.5});
    all.push_back({"gap1mm", "два куба с зазором 1 мм", {floor, {cube, {-0.2005, 0.2, 0}}, {cube, {0.2005, 0.205, 0}}}, {}, 3});
    all.push_back({"cube100", "куб 100:1 на лёгком кубе", {floor, {cube, {0, 0.2, 0}}, {cube, {0, 0.6, 0}, 100000}}, {}, 5});
    // Высокий столбик, как в окне (viewer, «столбик из … кубов»): кубы с ребром 20 см висят в 1 см
    // друг над другом и садятся снизу вверх, верхний падает с метра. Опора от пола должна пройти
    // через сто контактов: проходы мягкого шага не доносят её за кадр, кубы проседают друг в друга
    // и вылетают вбок (overlap_mm, drift_mm). Точный шаг держит его с перекрытием 0.
    SceneSpec column{"column100", "столбик из 100 кубов, падают с 1 см", {floor}, {}, 5, false, 2};
    for (int k = 0; k < 100; ++k) column.boxes.push_back({{0.1, 0.1, 0.1}, {0, 0.11 + 0.21 * k, 0}});
    all.push_back(column);
    const double release = 2 * kScenePi / 3;
    all.push_back({"pendulum120", "маятник 120°", {{{0.05, 0.05, 0.05}, pivot, 0}, {{0.4, 0.03, 0.03}, pivot + 0.4 * V3{std::sin(release), -std::cos(release), 0}, 1000, aboutZ(release - kScenePi / 2)}}, {{0, 1, pivot, Link::Hinge}}, 10, true});
    SceneSpec beam{"beam6", "балка из 6 сваренных брусков", {{{0.05, 0.05, 0.05}, pivot, 0}}, {}, 5}, chain{"chain100", "цепь из 10 шарниров, груз 100:1", {{{0.05, 0.05, 0.05}, pivot, 0}}, {}, 5};
    for (int i = 0; i < 6; ++i) beam.boxes.push_back({bar, pivot + V3{0.1 + 0.2 * i, 0, 0}}), beam.joints.push_back({i, i + 1, pivot + V3{0.2 * i, 0, 0}, Link::Weld});
    for (int i = 0; i < 10; ++i) chain.boxes.push_back({bar, pivot + V3{0.1 + 0.2 * i, 0, 0}, i == 9 ? 100000.0 : 1000.0}), chain.joints.push_back({i, i + 1, pivot + V3{0.2 * i, 0, 0}, Link::Hinge});
    all.push_back(beam), all.push_back(chain);
    return all;
}

// splitmix64: одинаковая последовательность на любой платформе; uniform() — в [−1, 1).
class Noise {
public:
    explicit Noise(std::uint64_t seed) : m_state(seed * 0x9E3779B97F4A7C15ull) {}
    double uniform() {
        std::uint64_t z = (m_state += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull, z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return double((z ^ (z >> 31)) >> 11) / double(1ull << 52) - 1;
    }

private:
    std::uint64_t m_state;
};

inline SceneSpec variant(SceneSpec s, int index) {
    if (index == 0) return s;
    Noise noise{std::uint64_t(index)};
    for (BoxSpec& b : s.boxes) b.density *= b.density == 0 ? 1 : 1 + 0.01 * noise.uniform();
    if (!s.joints.empty()) return s;
    std::map<long, std::vector<BoxSpec*>> layers; // слой — тела с одной высотой центра, снизу вверх
    for (BoxSpec& b : s.boxes)
        if (b.density != 0) layers[std::lround(b.at.y * 1e6)].push_back(&b);
    double lift = 0;
    for (auto& [height, layer] : layers) {
        const V3 shift{0.5e-3 * noise.uniform(), 0, 0.5e-3 * noise.uniform()};
        lift += 0.25e-3 * (1 + noise.uniform());
        const char* turned = std::getenv("YAW_DEG"); // размах поворота слоя вокруг вертикали, ° (по умолчанию 0,2)
        const double yaw = layer.size() == 1 ? (turned ? std::atof(turned) : 0.2) * kScenePi / 180 * noise.uniform() : 0;
        for (BoxSpec* b : layer) b->at = b->at + shift + V3{0, lift, 0}, b->turn = aboutY(yaw);
    }
    return s;
}

// Симметрия сцены (прибор В2): физика от неё не зависит, значит мерки обязаны совпасть с прогоном без неё, а разность мерок —
// то, что шаг добавил от себя (порядок обхода, округление). SHIFT_M=метров — вся сцена сдвинута на (d, 0, d); TURN=1 — повёрнута
// на четверть оборота вокруг вертикали, (x, y, z) → (z, y, −x): перестановка и смена знака, без округления; RENUMBER=зерно —
// тела в другом порядке. Поворот и порядок — только в сценах без сочленений (ось шарнира — ось z мира), это следит compare.
inline V3 quarterTurn(V3 p) { return {p.z, p.y, -p.x}; }
inline SceneSpec moved(SceneSpec s) {
    if (const char* shift = std::getenv("SHIFT_M")) {
        const V3 d{std::atof(shift), 0, std::atof(shift)};
        for (BoxSpec& b : s.boxes) b.at = b.at + d;
        for (JointSpec& j : s.joints) j.anchor = j.anchor + d;
    }
    if (std::getenv("TURN"))
        for (BoxSpec& b : s.boxes) {
            const V3 axis = quarterTurn({b.turn.x, b.turn.y, b.turn.z}); // R q R⁻¹ = (w, R u): поворот тела — тот же угол вокруг повёрнутой оси
            b.at = quarterTurn(b.at), b.velocity = quarterTurn(b.velocity), b.turn = {b.turn.w, axis.x, axis.y, axis.z}, b.half = {b.half.z, b.half.y, b.half.x};
            for (std::vector<V3>& hull : b.hulls)
                for (V3& p : hull) p = quarterTurn(p);
        }
    if (const char* order = std::getenv("RENUMBER")) {
        Noise noise{std::uint64_t(std::atoll(order))};
        for (size_t i = s.boxes.size(); i > 1; --i) std::swap(s.boxes[i - 1], s.boxes[size_t((noise.uniform() + 1) / 2 * double(i))]);
    }
    return s;
}

using Step = std::function<void(double)>;
using Read = std::function<std::vector<State>()>;
using Play = std::function<void(const Step&, const Read&)>;
// Программа движка: построить мир сцены, вызвать play(step, read), разрушить мир.
using Simulate = std::function<void(const SceneSpec&, const Play&)>;

struct Outcome { std::map<std::string, double> numbers; };

// FNV-1a по битам состояния всех тел каждого кадра: совпадение — побитовое совпадение следа.
inline void absorb(std::uint64_t& hash, const std::vector<State>& st) {
    for (const State& s : st) {
        const double v[13] = {s.at.x, s.at.y, s.at.z, s.turn.w, s.turn.x, s.turn.y, s.turn.z, s.v.x, s.v.y, s.v.z, s.w.x, s.w.y, s.w.z};
        unsigned char bytes[sizeof v];
        std::memcpy(bytes, v, sizeof v);
        for (unsigned char byte : bytes) hash = (hash ^ byte) * 1099511628211ull;
    }
}

// Дрожь, как её видит глаз, — после s.settle: наибольшая скорость точки тела по кадрам
// (|v| + |ω| · полудиагональ), развороты скорости тел (v · v прошлого кадра < 0 при |v| > 0,1 мм/с)
// и пробуждения спящих. Скорость в последнем кадре дрожи не видит: груда может стоять в среднем и
// дёргаться, а мигание сна меняет цвет тел при нулевой скорости.
struct Jitter {
    std::vector<double> peaks; // мм/с
    int reversals = 0, wakes = 0;
    std::vector<State> last;

    void add(const SceneSpec& s, const std::vector<State>& now) {
        double peak = 0;
        for (size_t i = 0; i < s.boxes.size(); ++i) {
            if (s.boxes[i].density == 0) continue;
            peak = std::max(peak, len(now[i].v) + len(now[i].w) * len(s.boxes[i].half));
            if (last.empty()) continue;
            reversals += dot(now[i].v, last[i].v) < 0 && len(now[i].v) > 1e-4;
            wakes += last[i].asleep && !now[i].asleep;
        }
        peaks.push_back(1e3 * peak), last = now;
    }
    double median() const {
        std::vector<double> sorted = peaks;
        std::sort(sorted.begin(), sorted.end());
        return sorted.empty() ? 0 : sorted[sorted.size() / 2];
    }
};

// Кадры по 1/60 с, пока не кончится время опыта или kWallBudget настоящего времени.
inline Outcome play(const SceneSpec& s, const Step& step, const Read& read, std::uint64_t& hash) {
    const std::vector<State> start = read();
    const auto clock = std::chrono::steady_clock::now();
    const auto wall = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - clock).count(); };
    double gap = 0, peak = 0, overlap = 0, overlapPeak = 0; // перекрытие после успокоения и за весь опыт
    int frames = 0;
    Jitter jitter;
    std::vector<double> highest(s.boxes.size(), -1e300);
    for (; frames < int(s.seconds * 60) && wall() < kWallBudget; ++frames) {
        step(1.0 / 60);
        const std::vector<State> now = read();
        absorb(hash, now);
        if (!s.joints.empty()) gap = std::max(gap, jointGap(s, now));
        const bool settled = frames + 1 >= int(s.settle * 60);
        if (settled) jitter.add(s, now);
        if (s.joints.empty()) {
            const double deepest = deepestOverlap(s, now);
            overlapPeak = std::max(overlapPeak, deepest), overlap = settled ? std::max(overlap, deepest) : overlap;
        }
        for (size_t i = 0; i < s.boxes.size(); ++i)
            if (s.boxes[i].density != 0) highest[i] = std::max(highest[i], now[i].at.y), peak = std::max(peak, len(now[i].v) + len(now[i].w) * len(s.boxes[i].half));
    }
    const std::vector<State> end = read();
    double drift = 0, speed = 0, sink = 0, overshoot = 0;
    for (size_t i = 0; i < s.boxes.size(); ++i) {
        if (s.boxes[i].density == 0) continue;
        overshoot = std::max(overshoot, highest[i] - end[i].at.y); // выше итогового положения — вылет
        const V3 d = end[i].at - start[i].at;
        drift = std::max(drift, std::hypot(d.x, d.z)), speed = std::max(speed, len(end[i].v)), sink = std::max(sink, -d.y);
    }
    Outcome o{{{"drift_mm", 1e3 * drift}, {"sink_mm", 1e3 * sink}, {"speed_mm_s", 1e3 * speed}, {"energy_J", energy(s, end) - energy(s, start)},
               {"ms_frame", 1e3 * wall() / std::max(frames, 1)}, {"done_s", frames / 60.0}, {"jitter_mm_s", jitter.median()},
               {"jitter_peak_mm_s", jitter.peaks.empty() ? 0 : *std::max_element(jitter.peaks.begin(), jitter.peaks.end())},
               {"reversals", double(jitter.reversals)}, {"wakes", double(jitter.wakes)}, {"peak_mm_s", 1e3 * peak}, {"overshoot_mm", 1e3 * overshoot}}};
    if (!s.joints.empty()) o.numbers["gap_mm"] = 1e3 * gap;
    else o.numbers["overlap_mm"] = 1e3 * overlap, o.numbers["overlap_peak_mm"] = 1e3 * overlapPeak;
    if (s.pendulum) {
        const V3 r = end[1].at - s.boxes[0].at;
        o.numbers["angle_err_rad"] = std::fabs(std::atan2(r.x, -r.y) - pendulumAngle(2 * kScenePi / 3, 0.4, 0.03, frames / 60.0));
    }
    return o;
}

// Строка журнала на сцену: у каждого числа — значения по вариантам, хэш — по всем вариантам.
inline void printRow(const std::string& engine, const SceneSpec& s, const std::vector<Outcome>& runs, std::uint64_t hash) {
    std::printf("{\"engine\":\"%s\",\"scene\":\"%s\",\"title\":\"%s\",\"variants\":%zu,\"numbers\":{", engine.c_str(), s.key, s.name, runs.size());
    const char* comma = "";
    for (const auto& [name, unused] : runs[0].numbers) {
        std::printf("%s\"%s\":[", comma, name.c_str());
        for (size_t k = 0; k < runs.size(); ++k) {
            const double v = runs[k].numbers.at(name); // взорвавшаяся сцена — законный итог: NaN по правилам JSON Python
            std::printf(std::isfinite(v) ? "%s%.9g" : "%sNaN", k ? "," : "", v);
        }
        std::printf("]"), comma = ",";
    }
    std::printf("},\"hash\":\"%016llx\"}\n", static_cast<unsigned long long>(hash));
    std::fflush(stdout);
}

// Трёхмерная пирамида кубов с ребром 40 см, в основании side × side, каждый куб лежит на четырёх
// нижних; всего side (side + 1) (2 side + 1) / 6 кубов.
inline SceneSpec pyramid3d(int side) {
    const double edge = 0.4, reach = std::fmax(5.0, edge * side / 2 + 1);
    SceneSpec scene{"pyramid3d", "трёхмерная пирамида", {BoxSpec{{reach, 0.5, reach}, {0, -0.5, 0}, 0}}, {}, 1};
    for (int level = 0; level < side; ++level)
        for (int i = 0; i < side - level; ++i)
            for (int k = 0; k < side - level; ++k)
                scene.boxes.push_back({{edge / 2, edge / 2, edge / 2}, {edge * (i - (side - level - 1) / 2.0), edge / 2 + edge * level, edge * (k - (side - level - 1) / 2.0)}});
    return scene;
}

// Дождь массового режима — та же сцена, что у прибора gpu-cubes и окна gpu-show (gpu/probe/CubeScenes.h): count кубов с
// ребром 10 см решёткой с шагом 13 см в 10 слоёв, сдвиг вбок до 5 мм, ящик — пол и четыре стенки толщиной 0,5 м.
// Куб едет по уступу к его краю (x = 0) и останавливается трением 0,5: overhang — на сколько метров за край зашёл бы его центр
// (путь до остановки v² / (2 μ g)). Твёрдый куб с центром за краем падает; если он там стоит — его держат точки площадки,
// которых под ним уже нет (цена повторного использования площадки).
inline SceneSpec ledge(double overhang) {
    const double start = -0.2, speed = std::sqrt(2 * 0.5 * kGravity * (overhang - start));
    return {"ledge", "куб у края уступа", {BoxSpec{{0.5, 0.25, 0.5}, {-0.5, -0.25, 0}, 0}, BoxSpec{{0.05, 0.05, 0.05}, {start, 0.05, 0}, 1000, {}, {speed, 0, 0}}}, {}, 3};
}

// Посадка: куб падает с высоты v² / (2g) на стопку из LANDING_STACK кубов (по умолчанию 5, зазоры 1 мм, сдвиг вбок как у дождя)
// и приходит на неё со скоростью speed, м/с: что контакт делает с быстрым телом — глубина входа, скорость после удара, энергия.
inline SceneSpec landing(double speed) {
    const char* tall = std::getenv("LANDING_STACK");
    const int stack = tall ? std::atoi(tall) : 5;
    SceneSpec scene{"landing", "посадка куба на стопку", {BoxSpec{{0.5, 0.25, 0.5}, {0, -0.25, 0}, 0}}, {}, 3};
    for (int i = 0; i <= stack; ++i) {
        const double jitter = 0.001 * (i % 11 * 7919 % 11 - 5), fall = i == stack ? speed * speed / (2 * kGravity) : 0.001;
        scene.boxes.push_back({{0.05, 0.05, 0.05}, {jitter, 0.05 + 0.101 * i + fall, -jitter}});
    }
    return scene;
}

// Кладка: 5 × 5 столбиков по 8 брусков разной высоты летит на пол со скоростью speed, м/с (BRICKS=м/с), и касается его в разные
// мгновения. Верхние бруски не вправе войти в нижние: точный ответ — перекрытия нет. BRICKS_GAP_MM — зазор между брусками столбика
// (по умолчанию 1 мм: соседи уже в касании; 30 мм — касания ещё нет).
inline SceneSpec fallingBricks(double speed) {
    const char* given = std::getenv("BRICKS_GAP_MM");
    const double gap = given ? 0.001 * std::atof(given) : 0.001;
    SceneSpec scene{"bricks", "кладка падает на пол", {BoxSpec{{5, 0.5, 5}, {0, -0.5, 0}, 0}}, {}, 3};
    Noise noise{13};
    for (int column = 0; column < 25; ++column) {
        double top = 0.325 + 0.025 * noise.uniform();
        for (int k = 0; k < 8; ++k) {
            const double half = 0.04 + 0.01 * noise.uniform();
            scene.boxes.push_back({{0.05, half, 0.05}, {0.101 * (column % 5 - 2), top + half, 0.101 * (column / 5 - 2)}, 1000, {}, {0, -speed, 0}});
            top += 2 * half + gap;
        }
    }
    return scene;
}

// Тяжёлое на лёгком, как сцена окна heavy: пять кубов 0,4 м по килограмму и сверху куб в тонну (HEAVY=1). Итог — позы тел
// (POSES_OUT): мягкие проходы вес тонны до пола не доносят, и столбик проседает или рушится.
inline SceneSpec heavyOnLight() {
    SceneSpec scene{"heavy", "куб в тонну на пяти кубах по килограмму", {BoxSpec{{5, 0.5, 5}, {0, -0.5, 0}, 0}}, {}, 5};
    for (int k = 0; k < 6; ++k) scene.boxes.push_back({{0.2, 0.2, 0.2}, {0, 0.2 + 0.4 * k, 0}, k < 5 ? 1 / 0.064 : 1000 / 0.064});
    return scene;
}

// Рой: count кубов с ребром 10 см на решётке летят к общему центру с закруткой — без тяжести и неподвижных тел система
// замкнута, удары и скольжение не вправе менять её импульс и момент импульса, а энергия не вправе расти (FREE=кубов, GRAVITY=0).
// FREE_APART=1 — кубы летят от центра и не сталкиваются: эталон прибора, все три величины обязаны стоять до округления.
inline SceneSpec swarm(int count) {
    const int side = int(std::ceil(std::cbrt(double(count))));
    const double inward = std::getenv("FREE_APART") ? -2.0 : 2.0;
    SceneSpec scene{"swarm", "рой кубов без тяжести", {}, {}, 5};
    Noise noise{7};
    for (int i = 0; i < count; ++i) {
        const V3 at{0.16 * (i % side - 0.5 * (side - 1)) + 0.01 * noise.uniform(), 0.16 * (i / side % side - 0.5 * (side - 1)) + 0.01 * noise.uniform(),
                    0.16 * (i / (side * side) - 0.5 * (side - 1)) + 0.01 * noise.uniform()};
        scene.boxes.push_back({{0.05, 0.05, 0.05}, at, 1000 * (1 + 0.5 * noise.uniform()), {}, -inward * at + cross(V3{0.4, 1.0, 0.2}, at)});
    }
    return scene;
}

inline SceneSpec rain(int count) {
    const char* tall = std::getenv("RAIN_LAYERS"); // слоёв решётки (по умолчанию 10): высота колонн — предел устойчивости стопки
    const int layers = tall ? std::atoi(tall) : 10, side = int(std::ceil(std::sqrt(double(count) / layers)));
    const char* gap = std::getenv("RAIN_GAP_MM"); // зазор между слоями, мм (по умолчанию 30): с ним растёт скорость посадки верхних слоёв
    const double pitch = 0.1 + (gap ? 0.001 * std::atof(gap) : 0.03), reach = pitch * side / 2 + 0.5, height = 0.2 + pitch * (count / (side * side) + 2), wall = 0.25;
    // Бросок, м/с: каждая составляющая скорости куба — случайная, до стольких по модулю; ящик закрыт крышкой — кубы летают и
    // сталкиваются внутри, как после взрыва в окне (без ключа — покой, крышки нет).
    const char* thrown = std::getenv("RAIN_SPEED");
    const double speed = thrown ? std::atof(thrown) : 0;
    SceneSpec scene{"rain", "дождь кубов", {BoxSpec{{reach + 2 * wall, wall, reach + 2 * wall}, {0, -wall, 0}, 0}}, {}, 3};
    for (const double sign : {-1.0, 1.0})
        scene.boxes.push_back({{wall, height / 2, reach}, {sign * (reach + wall), height / 2, 0}, 0}),
            scene.boxes.push_back({{reach, height / 2, wall}, {0, height / 2, sign * (reach + wall)}, 0});
    if (speed > 0) scene.boxes.push_back({{reach + 2 * wall, wall, reach + 2 * wall}, {0, height + wall, 0}, 0});
    Noise noise{11};
    for (int i = 0; i < count; ++i) {
        const int x = i % side, z = i / side % side, y = i / (side * side);
        const double jitter = 0.001 * (i % 11 * 7919 % 11 - 5); // = i · 7919 mod 11 без переполнения int
        const V3 velocity = speed > 0 ? speed * V3{noise.uniform(), noise.uniform(), noise.uniform()} : V3{};
        scene.boxes.push_back({{0.05, 0.05, 0.05}, {0.13 * (x - side / 2) + jitter, 0.06 + pitch * y, 0.13 * (z - side / 2) - jitter}, 1000, {}, velocity});
    }
    return scene;
}

// Цепи: решётка цепей из пяти брусков на шарнирах (ось z), подвешенных к общему потолку. Отпущены прямыми под углом 30° к
// отвесу и качаются; цепь длиной 1 м висит в 0,95 м над полом — нижнее звено ложится на пол: сочленения и контакты вместе.
inline SceneSpec chains(int count) {
    const int links = 5, side = int(std::ceil(std::sqrt(double(count) / links)));
    const double reach = 0.25 * side / 2 + 1.5, top = 0.95, tilt = kScenePi / 6;
    const V3 bar{0.1, 0.03, 0.03}, along{std::sin(tilt), -std::cos(tilt), 0};
    SceneSpec scene{"chains", "цепи на шарнирах над полом", {BoxSpec{{reach, 0.25, reach}, {0, -0.25, 0}, 0}, BoxSpec{{reach, 0.05, reach}, {0, top + 0.05, 0}, 0}}, {}, 3};
    for (int c = 0; c < side * side; ++c) {
        const V3 hook{0.25 * (c % side - side / 2), top, 0.12 * (c / side - side / 2)};
        for (int k = 0; k < links; ++k) {
            const int body = int(scene.boxes.size());
            scene.boxes.push_back({bar, hook + (0.1 + 0.2 * k) * along, 1000, aboutZ(tilt - kScenePi / 2)});
            scene.joints.push_back({k == 0 ? 1 : body - 1, body, hook + (0.2 * k) * along, Link::Hinge});
        }
    }
    return scene;
}

// --- Роботы: те же тела, что в gpu/probe/CubeScenes.h. Тело 0 — то, за которым следит след (кузов, площадка). ---

// Колесо вокруг оси z: радиус 15 см, ширина 10 см — пять восьмигранных призм по 2 см, повёрнутых на 0°, 15°, 30°, 15°, 0°:
// катится как 24-гранник. Призмы записаны от стороны outward = ±1 к другой: у зеркальной машинки — от наружной к середине.
inline std::vector<std::vector<V3>> wheelHulls(int outward) {
    std::vector<std::vector<V3>> slices;
    for (int k = 2; k >= -2; --k) {
        std::vector<V3> points;
        for (int corner = 0; corner < 8; ++corner)
            for (const double side : {-0.01, 0.01}) {
                const double turn = kScenePi / 12 * (2 - std::abs(k)) + kScenePi / 4 * corner;
                points.push_back({0.15 * std::cos(turn), 0.15 * std::sin(turn), 0.02 * outward * k + side});
            }
        slices.push_back(points);
    }
    return slices;
}

// Машинка: кузов 80 × 16 × 40 см (500 кг/м³) на четырёх колёсах; шарнир каждого — вокруг z, привод держит скорость −speed / R
// моментом до 20 Н·м. Точный ответ: кузов идёт вдоль x со скоростью speed · sin(π/24) / (π/24) (24-гранник катится без
// скольжения), вбок не уходит, стоит на высоте 0,25 м без наклона. mirrored — колёса бортов записаны зеркально (wheelHulls).
inline SceneSpec car(double speed, bool mirrored) {
    SceneSpec scene{"car", "машинка на четырёх моторных колёсах", {BoxSpec{{0.4, 0.08, 0.2}, {0, 0.25, 0}, 500}}, {}, 4};
    for (const double x : {-0.28, 0.28})
        for (const int side : {-1, 1}) {
            scene.joints.push_back({0, int(scene.boxes.size()), {x, 0.15, 0.27 * side}, Link::Hinge, {0, 0, 1}, -speed / 0.15, 20});
            scene.boxes.push_back({{}, {x, 0.15, 0.27 * side}, 1000, {}, {}, wheelHulls(mirrored ? side : 1)});
        }
    scene.boxes.push_back({{20, 0.25, 2}, {0, -0.25, 0}, 0});
    return scene;
}

// Подъёмник: площадка 80 × 10 × 80 см (500 кг/м³, 32 кг) с тремя кубами по 8 кг на ползуне по отвесу; привод 0,5 м/с силой до
// 3 000 Н, ход 0…1,5 м. Точный ответ: площадка идёт вверх на 0,5 м/с, через 3 с встаёт на верхнем пределе, кубы стоят на ней.
inline SceneSpec lift() {
    SceneSpec scene{"lift", "подъёмник на ползуне с пределами", {BoxSpec{{0.4, 0.05, 0.4}, {0, 0.1, 0}, 500}}, {}, 5};
    for (int k = 0; k < 3; ++k) scene.boxes.push_back({{0.1, 0.1, 0.1}, {0, 0.25 + 0.2 * k, 0}});
    scene.boxes.push_back({{2, 0.25, 2}, {0, -0.25, 0}, 0});
    scene.joints.push_back({4, 0, {0, 0.1, 0}, Link::Slider, {0, 1, 0}, 0.5, 3000, 0, 1.5});
    return scene;
}

// --- Силы извне и ведомые тела: сцены с точным ответом (законы — validation/robots.py) ---

// Брусок 40 × 10 × 40 см (16 кг) в воздухе под тягой thrust своих весов вверх и моментом torque, Н·м, вокруг отвеса.
// Точный ответ: a = (thrust − 1) g, ω = torque t / I, I = m (0,2² + 0,2²) / 3.
inline SceneSpec flight(const char* key, double thrust, double torque) {
    SceneSpec scene{key, "брусок в воздухе под тягой и моментом", {BoxSpec{{0.2, 0.05, 0.2}, {0, 1, 0}}}, {}, 2};
    scene.pushes.push_back({0, {0, thrust * massOf(scene.boxes[0]) * gravity(), 0}, {0, torque, 0}});
    return scene;
}

// Куб 8 кг на полу под силой force, Н, вдоль x. Трение 0,5: до μ m g = 39,24 Н стоит, выше — a = force / m − μ g.
inline SceneSpec shove(const char* key, double force) {
    SceneSpec scene{key, "куб на полу под силой вбок", {BoxSpec{{0.1, 0.1, 0.1}, {-6, 0.1, 0}}, BoxSpec{{8, 0.25, 2}, {0, -0.25, 0}, 0}}, {}, 2};
    scene.pushes.push_back({0, {force, 0, 0}, {}});
    return scene;
}

// Ведомая площадка идёт со скоростью velocity, на ней count кубов по 8 кг решёткой через 0,3 м. Точный ответ: кубы идут с ней;
// при ходе вбок на v сперва скользят и отстают на v² / (2 μ g).
inline SceneSpec carrier(const char* key, V3 velocity, int count) {
    const int across = int(std::ceil(std::sqrt(count)));
    SceneSpec scene{key, "ведомая площадка с кубами", {BoxSpec{{0.15 * across + 0.3, 0.05, 0.15 * across + 0.3}, {0, 0.95, 0}, 0, {}, velocity}}, {}, 3};
    for (int k = 0; k < count; ++k) scene.boxes.push_back({{0.1, 0.1, 0.1}, {0.3 * (k % across - 0.5 * (across - 1)), 1.1, 0.3 * (k / across - 0.5 * (across - 1))}});
    return scene;
}

// Ведомый толкатель идёт над полом на 0,3 м/с и через 5 см упирается в куб 8 кг. Точный ответ: куб идёт перед ним с его скоростью.
inline SceneSpec pusher() {
    const char* speed = std::getenv("PUSHER_SPEED"); // м/с толкателя (по умолчанию 0,3)
    const char* gap = std::getenv("PUSHER_GAP");     // м от толкателя до куба (по умолчанию 0,05)
    return {"pusher", "ведомый толкатель и куб на полу",
            {BoxSpec{{0.1, 0.1, 0.1}, {0, 0.11, 0}, 0, {}, {speed ? std::atof(speed) : 0.3, 0, 0}}, BoxSpec{{0.1, 0.1, 0.1}, {0.2 + (gap ? std::atof(gap) : 0.05), 0.1, 0}},
             BoxSpec{{4, 0.25, 2}, {2, -0.25, 0}, 0}}, {}, 3};
}

// Поле машинок: count машинок (car, 1 м/с, колёса зеркальны) на дорожках через 1,1 м, рядами через 6 м вдоль x, на общем полу;
// поле примерно квадратное. Точный ответ у каждой — как у одной.
inline SceneSpec carField(int count) {
    const SceneSpec one = car(1, true);
    const int across = int(std::ceil(std::sqrt(count * 6 / 1.1))), rows = (count + across - 1) / across;
    SceneSpec scene{"cars", "поле машинок на моторных колёсах", {}, {}, 4};
    for (int c = 0; c < count; ++c) {
        const V3 at{6.0 * (c / across - rows / 2), 0, 1.1 * (c % across - across / 2)};
        for (JointSpec j : one.joints) j.a += 5 * c, j.b += 5 * c, j.anchor = j.anchor + at, scene.joints.push_back(j);
        for (size_t i = 0; i + 1 < one.boxes.size(); ++i) scene.boxes.push_back(one.boxes[i]), scene.boxes.back().at = one.boxes[i].at + at;
    }
    scene.boxes.push_back({{3.0 * rows + 4, 0.25, 0.55 * across + 2}, {2, -0.25, 0}, 0});
    return scene;
}

// Сцена робота по имени (ROBOT): car — машинка с зеркальными колёсами, car_same — с одинаковыми, lift — подъёмник,
// cars — поле из CARS машинок. CAR_SPEED — скорость одной машинки, м/с (по умолчанию 1). Силы извне: drone — брусок под тягой
// 1,1 веса и моментом 0,1 Н·м, hover — под тягой в свой вес, shove и hold — куб на полу под силой 60 и 30 Н. Ведомые тела:
// belt — площадка с кубами идёт вбок на 0,5 м/с, hoist — вверх на 0,2 м/с (RIDERS — кубов на ней, по умолчанию 3), pusher —
// толкатель с кубом.
inline SceneSpec robot(const std::string& name) {
    const char *speed = std::getenv("CAR_SPEED"), *count = std::getenv("CARS"), *riders = std::getenv("RIDERS");
    if (name == "lift") return lift();
    if (name == "cars") return carField(count ? std::atoi(count) : 100);
    if (name == "car" || name == "car_same") return car(speed ? std::atof(speed) : 1, name == "car");
    if (name == "drone") return flight("drone", 1.1, 0.1);
    if (name == "hover") return flight("hover", 1, 0);
    if (name == "shove") return shove("shove", 60);
    if (name == "hold") return shove("hold", 30);
    if (name == "belt") return carrier("belt", {0.5, 0, 0}, riders ? std::atoi(riders) : 3);
    if (name == "hoist") return carrier("hoist", {0, 0.2, 0}, riders ? std::atoi(riders) : 3);
    if (name == "pusher") return pusher();
    throw std::runtime_error("ROBOT: car, car_same, lift, cars, drone, hover, shove, hold, belt, hoist или pusher");
}

// Наклон оси y тела от отвеса, °.
inline double tiltOf(const State& body) { return std::acos(std::fmin(1.0, rotate(body.turn, {0, 1, 0}).y)) * 180 / kScenePi; }

// Ездоки — подвижные тела без сочленений (кубы на площадке).
inline std::vector<size_t> ridersOf(const SceneSpec& scene) {
    std::vector<bool> joined(scene.boxes.size(), false);
    for (const JointSpec& j : scene.joints) joined[size_t(j.a)] = joined[size_t(j.b)] = true;
    std::vector<size_t> riders;
    for (size_t i = 1; i < scene.boxes.size(); ++i)
        if (scene.boxes[i].density != 0 && !joined[i]) riders.push_back(i);
    return riders;
}

// Скорость по свободе сочленения: тела b относительно a вокруг оси шарнира, рад/с, или вдоль оси ползуна, м/с, — её держит привод.
inline double freedomSpeed(const SceneSpec& scene, const JointSpec& j, const std::vector<State>& st) {
    const State &a = st[size_t(j.a)], &b = st[size_t(j.b)];
    const V3 axis = rotate(a.turn, unrotate(scene.boxes[size_t(j.a)].turn, j.axis));
    return j.link == Link::Slider ? dot(b.v - a.v, axis) : dot(b.w - a.w, axis);
}

// Строка следа робота на кадр: место тела 0, его скорость и вращение, наклон от отвеса и поворот вокруг отвеса, °, наибольший
// разрыв сочленений, мм, наибольшие уход ездока от своего места на теле 0, мм, и его скорость относительно тела 0, м/с, и
// скорость по свободе первого сочленения (freedomSpeed; без сочленений — 0).
inline void printRobot(const SceneSpec& scene, const std::vector<size_t>& riders, int frame, const std::vector<State>& st) {
    const V3 forward = rotate(st[0].turn, {1, 0, 0});
    double away = 0, apart = 0;
    for (const size_t i : riders)
        away = std::fmax(away, len((st[i].at - st[0].at) - (scene.boxes[i].at - scene.boxes[0].at))), apart = std::fmax(apart, len(st[i].v - st[0].v));
    std::printf("{\"frame\":%d,\"at\":[%.6f,%.6f,%.6f],\"v\":[%.6f,%.6f,%.6f],\"spin\":[%.6f,%.6f,%.6f],\"tilt_deg\":%.4f,\"yaw_deg\":%.4f,\"gap_mm\":%.4f,\"riders_mm\":%.4f,"
                "\"riders_m_s\":%.6f,\"drive\":%.5f}\n", frame, st[0].at.x, st[0].at.y, st[0].at.z, st[0].v.x, st[0].v.y, st[0].v.z, st[0].w.x, st[0].w.y, st[0].w.z,
                tiltOf(st[0]), std::atan2(-forward.z, forward.x) * 180 / kScenePi, 1000 * jointGap(scene, st), 1000 * away, apart,
                scene.joints.empty() ? 0 : freedomSpeed(scene, scene.joints[0], st));
}

// Ведущие тела сочленений (тело a, а при неподвижном a — тело b: кузов, площадка) одной строкой JSON: место в кадре 60, место
// и наклон в конце — по ним validation/robots.py считает, сколько роботов поля держит закон. Сочленения одного робота идут подряд.
inline void printRobots(const SceneSpec& scene, const std::vector<State>& early, const std::vector<State>& end) {
    std::printf("{\"kind\":\"robots\",\"poses\":[");
    size_t last = scene.boxes.size();
    for (const JointSpec& j : scene.joints) {
        const size_t leader = size_t(scene.boxes[size_t(j.a)].density != 0 ? j.a : j.b);
        if (leader == last) continue;
        const State &a = early[leader], &b = end[leader];
        std::printf("%s[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.3f]", last == scene.boxes.size() ? "" : ",", a.at.x, a.at.y, a.at.z, b.at.x, b.at.y, b.at.z, tiltOf(b));
        last = leader;
    }
    std::printf("]}\n");
}

// Робот против точного ответа: frames кадров по 1/60 с, строка следа на кадр, ведущие тела и итог — время шага на кадр.
// Законы и допуски по ним считает validation/robots.py.
inline void robotRun(const std::string& engine, const Simulate& simulate, const SceneSpec& scene, int frames) {
    simulate(scene, [&](const Step& step, const Read& read) {
        double total = 0;
        std::vector<State> early = read();
        const std::vector<size_t> riders = ridersOf(scene);
        for (int frame = 1; frame <= frames; ++frame) {
            const auto start = std::chrono::steady_clock::now();
            step(1.0 / 60);
            total += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
            const std::vector<State> now = read();
            printRobot(scene, riders, frame, now);
            if (frame == 60) early = now;
        }
        printRobots(scene, early, read());
        std::printf("{\"kind\":\"robot\",\"engine\":\"%s\",\"scene\":\"%s\",\"frames\":%d,\"ms_frame\":%.4f}\n", engine.c_str(), scene.key, frames, total / frames);
    });
}

// --- Сложные тела из выпуклых оболочек: те же виды, что в gpu/probe/CubeScenes.h ---

// Восемь углов бруска с полуразмерами h вокруг c.
inline std::vector<V3> boxPoints(V3 h, V3 c) {
    std::vector<V3> corners;
    for (int k = 0; k < 8; ++k) corners.push_back(c + V3{k & 1 ? h.x : -h.x, k & 2 ? h.y : -h.y, k & 4 ? h.z : -h.z});
    return corners;
}

// Табурет: сиденье 30 × 5 × 30 см на четырёх ножках 5 × 20 × 5 см.
inline std::vector<std::vector<V3>> stoolHulls() {
    std::vector<std::vector<V3>> hulls{boxPoints({0.15, 0.025, 0.15}, {0, 0.225, 0})};
    for (const double x : {-0.12, 0.12})
        for (const double z : {-0.12, 0.12}) hulls.push_back(boxPoints({0.025, 0.1, 0.025}, {x, 0.1, z}));
    return hulls;
}

// Ёж: три бруска 40 × 6 × 6 см крест-накрест; уголок «Г»: брусок 30 × 6 × 10 см и стойка 6 × 24 × 10 см.
inline std::vector<std::vector<V3>> jackHulls() {
    return {boxPoints({0.2, 0.03, 0.03}, {}), boxPoints({0.03, 0.2, 0.03}, {}), boxPoints({0.03, 0.03, 0.2}, {})};
}
inline std::vector<std::vector<V3>> cornerHulls() { return {boxPoints({0.15, 0.03, 0.05}, {0, 0.03, 0}), boxPoints({0.03, 0.12, 0.05}, {-0.12, 0.18, 0})}; }

// Тор: восьмиугольник сечения радиуса 4 см на расстоянии 11 см от оси y — 12 клиньев, каждый — оболочка сечения на двух
// соседних углах поворота (как CompoundBodyBuilder::revolved).
inline std::vector<std::vector<V3>> torusHulls() {
    std::vector<std::vector<V3>> wedges;
    for (int s = 0; s < 12; ++s) {
        std::vector<V3> wedge;
        for (int k = 0; k < 8; ++k)
            for (const int t : {s, s + 1}) {
                const double a = 2 * kScenePi * k / 8, r = 0.11 + 0.04 * std::cos(a), b = 2 * kScenePi * t / 12;
                wedge.push_back({r * std::cos(b), 0.04 * std::sin(a), r * std::sin(b)});
            }
        wedges.push_back(wedge);
    }
    return wedges;
}

// Поворот вектором θ: на угол |θ| вокруг θ / |θ|.
inline Q rotationOf(V3 theta) {
    const double angle = len(theta);
    if (angle == 0) return {};
    const double s = std::sin(angle / 2) / angle;
    return {std::cos(angle / 2), s * theta.x, s * theta.y, s * theta.z};
}

// Дождь сложных тел: count тел четырёх видов по очереди — табурет (сосна, 600 кг/м³), ёж, уголок, тор — решёткой с шагом
// 55 см в четыре слоя, каждое повёрнуто по-своему, падают в ящик — пол и четыре стенки толщиной 0,5 м.
inline SceneSpec shapesRain(int count) {
    const std::vector<std::vector<V3>> kinds[] = {stoolHulls(), jackHulls(), cornerHulls(), torusHulls()};
    const int layers = 4, side = int(std::ceil(std::sqrt(double(count) / layers)));
    const double pitch = 0.55, reach = pitch * side / 2 + 0.5, height = 1 + pitch * (count / (side * side) + 2), wall = 0.25;
    SceneSpec scene{"shapes", "дождь сложных тел", {BoxSpec{{reach + 2 * wall, wall, reach + 2 * wall}, {0, -wall, 0}, 0}}, {}, 3};
    for (const double sign : {-1.0, 1.0})
        scene.boxes.push_back({{wall, height / 2, reach}, {sign * (reach + wall), height / 2, 0}, 0}),
            scene.boxes.push_back({{reach, height / 2, wall}, {0, height / 2, sign * (reach + wall)}, 0});
    for (int i = 0; i < count; ++i) {
        const int x = i % side, z = i / side % side, y = i / (side * side);
        const V3 at{pitch * (x - side / 2), 0.4 + pitch * y, pitch * (z - side / 2)};
        scene.boxes.push_back({{}, at, i % 4 == 0 ? 600.0 : 1000.0, rotationOf({0.37 * (i % 7), 0.61 * (i % 11), 0.23 * (i % 5)}), {}, kinds[i % 4]});
    }
    return scene;
}

// Произведение поворотов: сначала b, затем a.
inline Q operator*(Q a, Q b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
// Поворот углами в градусах, как строка rotation сцены окна: R = Rx Ry Rz — сначала вокруг z.
inline Q turnXYZ(double x, double y, double z) {
    const double k = kScenePi / 180;
    return rotationOf({k * x, 0, 0}) * rotationOf({0, k * y, 0}) * rotationOf({0, 0, k * z});
}

// Кольцо сцены окна «цепь и чайники»: тор 30 × 5,8 × 30 см (осевая окружность 12,1 см, трубка 2,9 см) сеткой 48 × 16 точек, разрезанный
// на 16 клиньев по три шага сетки — по 64 точки (hulls 16 в сцене; части окно строит из точек самой сетки).
inline std::vector<std::vector<V3>> ringHulls() {
    constexpr int around = 48, tube = 16, wedges = 16;
    std::vector<std::vector<V3>> hulls;
    for (int s = 0; s < wedges; ++s) {
        std::vector<V3> hull;
        for (int t = s * around / wedges; t <= (s + 1) * around / wedges; ++t)
            for (int k = 0; k < tube; ++k) {
                const double a = 2 * kScenePi * k / tube, r = 0.121 + 0.029 * std::cos(a), b = 2 * kScenePi * t / around;
                hull.push_back({r * std::cos(b), 0.029 * std::sin(a), r * std::sin(b)});
            }
        hulls.push_back(hull);
    }
    return hulls;
}

// Ручка «C» в плоскости xy из трёх брусков толщиной 2 t: верх и низ от стенки x0 до края x1 на высоте ±y1, стойка у края.
inline void addHandle(std::vector<std::vector<V3>>& hulls, double x0, double x1, double y1, double t) {
    const double side = x1 > x0 ? 1 : -1;
    for (const double y : {y1 - t, t - y1}) hulls.push_back(boxPoints({std::fabs(x1 - x0) / 2, t, t}, {(x0 + x1) / 2, y, 0}));
    hulls.push_back(boxPoints({t, y1 - 2 * t, t}, {x1 - side * t, 0, 0}));
}

// Кружка 30 × 20 × 24 см частями, как в сцене окна (hulls 24): стенка — 20 секторов кольца 10,8…12 см над дном 1,5 см, дно, ручка на
// стороне +x до 18 см от оси. Начало — середина охватывающего бруска, как ставит тело окно: ось кружки на 3 см в −x.
inline std::vector<std::vector<V3>> mugHulls() {
    constexpr int sectors = 20;
    const double outer = 0.12, inner = 0.108, half = 0.1, floor = 0.015, axis = -0.03;
    std::vector<std::vector<V3>> hulls;
    std::vector<V3> bottom;
    for (int s = 0; s < sectors; ++s) {
        std::vector<V3> wall;
        for (const int t : {s, s + 1}) {
            const double b = 2 * kScenePi * t / sectors, c = std::cos(b), d = std::sin(b);
            for (const double r : {inner, outer})
                for (const double y : {floor - half, half}) wall.push_back({axis + r * c, y, r * d});
        }
        hulls.push_back(wall);
        const double b = 2 * kScenePi * s / sectors;
        for (const double y : {-half, floor - half}) bottom.push_back({axis + outer * std::cos(b), y, outer * std::sin(b)});
    }
    hulls.push_back(bottom);
    addHandle(hulls, axis + outer - 0.004, axis + 0.18, 0.07, 0.007);
    return hulls;
}

// Чайник 60 × 33,1 × 39,4 см частями: тело вращения — 12 долек по профилю радиусов, крышка с шишкой, носик — три сужающихся звена до
// края +x, ручка — три бруска на стороне −x. Начало — середина охватывающего бруска.
inline std::vector<std::vector<V3>> teapotHulls() {
    constexpr int slices = 12;
    const double ys[] = {-0.1655, -0.13, -0.08, -0.03, 0.02, 0.06, 0.09}, rs[] = {0.15, 0.18, 0.195, 0.197, 0.185, 0.155, 0.12};
    std::vector<std::vector<V3>> hulls;
    std::vector<V3> lid{{0, 0.1655, 0}};
    for (int s = 0; s < slices; ++s) {
        std::vector<V3> slice{{0, ys[0], 0}, {0, ys[6], 0}};
        for (const int t : {s, s + 1}) {
            const double b = 2 * kScenePi * t / slices;
            for (int k = 0; k < 7; ++k) slice.push_back({rs[k] * std::cos(b), ys[k], rs[k] * std::sin(b)});
        }
        hulls.push_back(slice);
        const double b = 2 * kScenePi * s / slices, c = std::cos(b), d = std::sin(b);
        lid.insert(lid.end(), {{0.12 * c, 0.09, 0.12 * d}, {0.06 * c, 0.135, 0.06 * d}, {0.02 * c, 0.1655, 0.02 * d}});
    }
    hulls.push_back(lid);
    for (int k = 0; k < 3; ++k) {
        std::vector<V3> link;
        for (const int e : {k, k + 1}) {
            const double f = e / 3.0, x = 0.17 + 0.11 * f, y = -0.06 + 0.15 * f, w = 0.03 - 0.012 * f;
            for (int c = 0; c < 4; ++c) link.push_back({x + (c & 1 ? w : -w), y, c & 2 ? w : -w});
        }
        hulls.push_back(link);
    }
    addHandle(hulls, -0.18, -0.3, 0.08, 0.012);
    return hulls;
}

// Цепь и чайники — сцена окна редактора (chain-and-teapots.kscene в kinetica-editor), на которой окно сравнивает движки: цепь из links
// сцепленных колец висит на перекладине, отведённая на 50° от отвеса, и бьёт по чайнику; три кольца падают на столбик; четыре кружки
// и два чайника стоят на полу. Плотность 500 кг/м³, позы — из сцены окна. Шариков, которые окно бросает в кружки, нет: шара у сцен
// сравнения нет.
inline SceneSpec ringChain(int links) {
    SceneSpec scene{"rings", "цепь и чайники", {BoxSpec{{2, 0.01, 2}, {0, -0.011, 0}, 0}, BoxSpec{{0.4, 0.02, 0.02}, {0, 1.85, 0}, 0}}, {}, 3};
    for (const double x : {-0.42, 0.42}) scene.boxes.push_back({{0.03, 0.94, 0.03}, {x, 0.94, 0}, 0});
    scene.boxes.push_back({{0.03, 0.3, 0.03}, {1.2, 0.3, -0.8}, 0});
    const std::vector<std::vector<V3>> ring = ringHulls(), mug = mugHulls(), teapot = teapotHulls();
    for (int k = 0; k < links; ++k)
        scene.boxes.push_back({{}, {0, 1.8114327 - 0.102846 * k, -0.045962665 - 0.12256712 * k}, 500, k % 2 ? turnXYZ(140, 0, 0) : turnXYZ(50, 0, -90), {}, ring});
    for (int k = 0; k < 3; ++k) scene.boxes.push_back({{}, {1.2, 0.9 + 0.25 * k, -0.8}, 500, {}, {}, ring});
    for (int k = 0; k < 4; ++k) scene.boxes.push_back({{}, {-0.9 + 0.6 * k, 0.1, 1}, 500, {}, {}, mug});
    scene.boxes.push_back({{}, {0, 0.166, 0.3}, 500, turnXYZ(0, 15, 0), {}, teapot});
    scene.boxes.push_back({{}, {-1.1, 0.166, -0.6}, 500, turnXYZ(0, 40, 0), {}, teapot});
    return scene;
}

// Цепь из торов, как chain стандартных сцен (StandardScenes.cpp, torusChain): верхнее звено неподвижно, шесть висят, соседние
// повёрнуты на 90°; тор — 32 клина по 16-угольнику сечения (CompoundBodyBuilder::torus(0,2; 0,04; 2000 кг/м³)).
inline SceneSpec torusChain() {
    std::vector<std::vector<V3>> wedges;
    for (int s = 0; s < 32; ++s) {
        std::vector<V3> wedge;
        for (int k = 0; k < 16; ++k)
            for (const int t : {s, s + 1}) {
                const double a = 2 * kScenePi * k / 16, r = 0.2 + 0.04 * std::cos(a), b = 2 * kScenePi * t / 32;
                wedge.push_back({r * std::cos(b), 0.04 * std::sin(a), r * std::sin(b)});
            }
        wedges.push_back(wedge);
    }
    SceneSpec scene{"torus_chain", "цепь из торов", {BoxSpec{{10, 0.5, 10}, {0, -0.5, 0}, 0}}, {}, 6};
    for (int k = 0; k < 7; ++k)
        scene.boxes.push_back({{}, {0, 3 - 0.30 * k, 0}, k == 0 ? 0.0 : 2000.0, k % 2 ? turnXYZ(0, 0, 90) : turnXYZ(90, 0, 0), {}, wedges});
    if (const char* kick = std::getenv("TORUS_KICK")) scene.boxes.back().velocity = {std::atof(kick), 0, 0}; // нижнее звено толкнуто вбок, м/с
    return scene;
}

// TORUS_CHAIN=секунд (TORUS_KICK=м/с — нижнее звено в начале толкнуто вбок): раз в полсекунды наибольшая скорость (м/с) и угловая скорость (рад/с) висящих звеньев; вердикт сцены chain —
// звено быстрее 5 см/с. Позы кадров — POSES_OUT, как у benchmark.
inline void torusChainRun(const std::string& engine, const Simulate& simulate, double seconds) {
    const SceneSpec scene = torusChain();
    simulate(scene, [&](const Step& step, const Read& read) {
        std::FILE* poses = std::getenv("POSES_OUT") ? std::fopen(std::getenv("POSES_OUT"), "w") : nullptr;
        std::printf("%s, %s\n", engine.c_str(), scene.name);
        double fastest = 0, spin = 0;
        for (int frame = 1; frame <= int(seconds * 60); ++frame) {
            step(1.0 / 60);
            const std::vector<State> st = read();
            for (size_t i = 2; i < st.size(); ++i) fastest = std::fmax(fastest, len(st[i].v)), spin = std::fmax(spin, len(st[i].w));
            if (poses) {
                for (const State& state : st) std::fprintf(poses, "%.9g %.9g %.9g %.9g %.9g %.9g %.9g ", state.at.x, state.at.y, state.at.z, state.turn.w, state.turn.x, state.turn.y, state.turn.z);
                std::fputc('\n', poses);
            }
            if (frame % 30) continue;
            std::printf("  %5.1f с: звено до %.4f м/с, %.3f рад/с\n", frame / 60.0, fastest, spin);
            fastest = spin = 0;
        }
        if (poses) std::fclose(poses);
    });
}

// Крайние точки points вдоль directions направлений, равномерно разбросанных по сфере (решётка Фибоначчи); не больше точек — все.
// Так окно редактора упрощает оболочку для Box3D (kinetica-dev, spatial/HullPoints.h, extremePoints).
inline std::vector<V3> extremePoints(const std::vector<V3>& points, int directions) {
    if (int(points.size()) <= directions) return points;
    std::vector<V3> picked;
    for (int k = 0; k < directions; ++k) {
        const double y = 1 - 2 * (k + 0.5) / directions, r = std::sqrt(std::max(0.0, 1 - y * y)), a = 2.39996323 * k;
        const V3 d{r * std::cos(a), y, r * std::sin(a)};
        const V3 extreme = *std::max_element(points.begin(), points.end(), [&](V3 p, V3 q) { return dot(p, d) < dot(q, d); });
        if (std::none_of(picked.begin(), picked.end(), [&](V3 p) { return p.x == extreme.x && p.y == extreme.y && p.z == extreme.z; })) picked.push_back(extreme);
    }
    return picked;
}

// Сцена окна редактора, выгруженная его фасадом (KpFacade) перед первым шагом такой, какой её получает движок: на тело — строка
// `body N position x y z orientation w x y z inverse_mass m inverse_inertia ix iy iz friction μ restitution e density ρ`, затем части —
// `part sphere radius r` или `part hull vertices n radius r` и n строк `x y z` (вершины в осях формы; скругления у оболочек окна нет),
// за каждой частью — `placement x y z w x y z` (поза формы в осях тела). Тело — составное из частей, как у фасада; масса — по плотности.
// Сочленение — `joint hinge|weld|slider|ball a b anchor x y z axis x y z speed с strength F` (мир, начало сцены; editor_scene.py);
// `group g` в строке тела — группа без взаимных столкновений. Незнакомое слово — ошибка: прежний разбор молча пропускал строки joint.
inline SceneSpec editorScene(const char* path) {
    SceneSpec scene{"editor", "сцена окна", {}, {}, 3};
    std::FILE* file = std::fopen(path, "r");
    if (!file) std::fprintf(stderr, "нет файла %s\n", path), std::exit(2);
    const auto number = [&] { double x = 0; return std::fscanf(file, "%lf", &x) == 1 ? x : 0.0; };
    const auto vector = [&] { const double x = number(), y = number(); return V3{x, y, number()}; };
    const auto turn = [&] { // в выгрузке шесть знаков: длину возвращаем к единице
        const double w = number(), x = number(), y = number(), z = number(), n = std::sqrt(w * w + x * x + y * y + z * z);
        return Q{w / n, x / n, y / n, z / n};
    };
    const auto fail = [&](const char* word, const char* what) {
        std::fprintf(stderr, "%s: в строке joint %s «%s»\n", path, what, word), std::exit(2);
    };
    const auto expect = [&](const char* word) {
        char label[16] = "";
        if (std::fscanf(file, "%15s", label) != 1 || std::strcmp(label, word) != 0) fail(word, "нет слова");
    };
    const auto joint = [&] {
        char kind[16] = "";
        if (std::fscanf(file, "%15s", kind) != 1) fail("", "нет вида");
        JointSpec j{int(number()), int(number()), {}, Link::Hinge};
        expect("anchor"), j.anchor = vector();
        expect("axis"), j.axis = vector();
        expect("speed"), j.speed = number();
        expect("strength"), j.strength = number();
        const std::string name = kind;
        if (name != "hinge" && name != "weld" && name != "slider" && name != "ball") fail(kind, "незнакомый вид");
        j.link = name == "weld" ? Link::Weld : name == "slider" ? Link::Slider : name == "ball" ? Link::Ball : Link::Hinge;
        return j;
    };
    std::vector<V3> points;
    double radius = 0;
    int vertices = 0;
    char word[64];
    while (std::fscanf(file, "%63s", word) == 1 && std::strcmp(word, "world") != 0) {
        const std::string w = word;
        BoxSpec& body = w == "body" ? (scene.boxes.emplace_back(), number(), scene.boxes.back()) : scene.boxes.back();
        if (w == "position") body.at = vector();
        else if (w == "orientation") body.turn = turn();
        else if (w == "friction") body.friction = number();
        else if (w == "restitution") body.restitution = number();
        else if (w == "density") body.density = number();
        else if (w == "group") body.group = int(number());
        else if (w == "joint") scene.joints.push_back(joint());
        else if (w == "sphere") vertices = -1;
        else if (w == "vertices") vertices = int(number());
        else if (w == "radius") for (radius = number(); vertices > 0; --vertices) points.push_back(vector());
        else if (w == "placement") {
            const V3 at = vector();
            const Q q = turn();
            for (V3& p : points) p = at + rotate(q, p);
            if (vertices < 0) body.balls.push_back({at, radius});
            else body.hulls.push_back(points);
            points.clear(), vertices = 0;
        } else if (w != "body" && w != "part" && w != "hull" && w != "inverse_mass" && w != "inverse_inertia" && !std::isdigit(static_cast<unsigned char>(w.back()))) {
            std::fprintf(stderr, "%s: незнакомое слово «%s»\n", path, word), std::exit(2);
        }
    }
    std::fclose(file);
    return scene;
}

// Замер скорости: frames кадров по 1/60 с; печатается среднее и наибольшее время кадра и сколько тел ушло вбок дальше 5 см
// от начального места (колонна дождя упала, пирамида поехала) — одна ли задача решена. Постройка мира в замер не входит.
// Строка следа кадра (TRACE=1): наибольшие по подвижным телам уход вбок от начала и опускание, мм, и наклон оси Y от
// вертикали, °; инварианты — энергия, Дж, импульс, кг·м/с, и момент импульса, кг·м²/с (величина вектора: у замкнутой системы
// векторы постоянны, поэтому постоянны и величины). По следам двух движков на одной сцене видно, с какого кадра и чем они расходятся.
// fastest_m_s — наибольшая скорость тела; overlap_mm — наибольшее перекрытие пар брусков (перебор всех пар: только в сценах
// до 256 тел, иначе −1).
inline void printTrace(const SceneSpec& scene, int frame, const std::vector<State>& st) {
    const Invariants total = invariants(scene, st);
    double away = 0, drop = 0, tilt = 0, fastest = 0;
    for (size_t i = 0; i < scene.boxes.size(); ++i) {
        if (scene.boxes[i].density == 0) continue;
        fastest = std::fmax(fastest, len(st[i].v));
        away = std::fmax(away, std::hypot(st[i].at.x - scene.boxes[i].at.x, st[i].at.z - scene.boxes[i].at.z));
        drop = std::fmax(drop, scene.boxes[i].at.y - st[i].at.y);
        const double up = 1 - 2 * (st[i].turn.x * st[i].turn.x + st[i].turn.z * st[i].turn.z);
        tilt = std::fmax(tilt, std::acos(std::fmin(1.0, std::fmax(-1.0, up))));
    }
    std::printf("{\"frame\":%d,\"away_mm\":%.4f,\"drop_mm\":%.4f,\"tilt_deg\":%.4f,\"fastest_m_s\":%.4f,\"overlap_mm\":%.4f,\"energy_J\":%.6g,\"momentum\":[%.6g,%.6g,%.6g],"
                "\"angular\":[%.6g,%.6g,%.6g]}\n", frame, 1000 * away, 1000 * drop, tilt * 180 / kScenePi, fastest, scene.boxes.size() <= 256 ? 1000 * deepestOverlap(scene, st) : -1,
                energy(scene, st), total.momentum.x, total.momentum.y, total.momentum.z, total.angular.x, total.angular.y, total.angular.z);
}

// Осадка дождя против точного ответа (строка JSON): твёрдый куб слоя k лежит на высоте 0,05 + 0,1 k м — без зазора и
// перекрытия; sink — на сколько ниже лежит куб, мм. Считаются кубы, оставшиеся в своей колонне (ушли вбок меньше чем на
// 5 см): медиана и наибольшая осадка верхнего слоя, медиана по всем слоям, медиана скорости — всей, вертикальной и
// горизонтальной: твёрдый куб в покое стоит, скорость — дрожь решателя. У кучи другого точного
// ответа нет: сумма реакций пола равна весу всегда, когда импульс кучи не меняется, и о точности не говорит.
inline void printRainSink(const SceneSpec& scene, const std::vector<State>& st) {
    const size_t first = 5; // пол и четыре стенки
    double pitch = 1;       // шаг слоёв решётки: высота первого куба второго слоя над первым
    for (size_t i = first; i < scene.boxes.size(); ++i)
        if (scene.boxes[i].at.y > scene.boxes[first].at.y) { pitch = scene.boxes[i].at.y - scene.boxes[first].at.y; break; }
    const auto layerOf = [&](size_t i) { return std::lround((scene.boxes[i].at.y - scene.boxes[first].at.y) / pitch); };
    std::vector<double> top, all, speed, vertical, horizontal;
    for (size_t i = first; i < scene.boxes.size(); ++i) {
        if (std::hypot(st[i].at.x - scene.boxes[i].at.x, st[i].at.z - scene.boxes[i].at.z) > 0.05) continue;
        const double sink = 1000 * (0.05 + 0.1 * double(layerOf(i)) - st[i].at.y);
        all.push_back(sink), speed.push_back(1000 * len(st[i].v));
        vertical.push_back(1000 * std::fabs(st[i].v.y)), horizontal.push_back(1000 * std::hypot(st[i].v.x, st[i].v.z));
        if (layerOf(i) == layerOf(scene.boxes.size() - 1)) top.push_back(sink);
    }
    const auto median = [](std::vector<double>& v) { return v.empty() ? 0 : (std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()), v[v.size() / 2]); };
    std::printf("{\"kind\":\"rain_sink\",\"cubes\":%zu,\"standing\":%zu,\"top_cubes\":%zu,\"top_sink_median_mm\":%.4f,\"top_sink_max_mm\":%.4f,"
                "\"all_sink_median_mm\":%.4f,\"speed_median_mm_s\":%.4f,\"speed_vertical_median_mm_s\":%.4f,\"speed_horizontal_median_mm_s\":%.4f}\n",
                scene.boxes.size() - first, all.size(), top.size(), median(top), top.empty() ? 0 : *std::max_element(top.begin(), top.end()), median(all),
                median(speed), median(vertical), median(horizontal));
}

// Сочленения массовой сцены одной строкой: разрыв общих точек, мм, — медиана и наибольший; медиана скорости тел; пол (y = 0):
// на сколько под него ушёл нижний угол самого утонувшего бруска, мм, и сколько брусков его касаются (угол ниже 1 мм над
// полом); нечисел в позах.
inline void printJointGap(const SceneSpec& scene, const std::vector<State>& st) {
    std::vector<double> gap, speed;
    double deepest = 0;
    int resting = 0, broken = 0;
    for (const JointSpec& j : scene.joints) gap.push_back(1000 * gapOf(scene, j, st));
    for (size_t i = 0; i < scene.boxes.size(); ++i) {
        const V3 h = scene.boxes[i].half;
        if (scene.boxes[i].density == 0) continue;
        const double reach = std::fabs(rotate(st[i].turn, {h.x, 0, 0}).y) + std::fabs(rotate(st[i].turn, {0, h.y, 0}).y) + std::fabs(rotate(st[i].turn, {0, 0, h.z}).y);
        const double low = st[i].at.y - reach;
        speed.push_back(1000 * len(st[i].v)), deepest = std::fmax(deepest, -1000 * low), resting += low < 0.001, broken += !std::isfinite(low);
    }
    const auto median = [](std::vector<double>& v) { return std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()), v[v.size() / 2]; };
    const double worst = *std::max_element(gap.begin(), gap.end());
    std::printf("{\"kind\":\"joint_gap\",\"bodies\":%zu,\"joints\":%zu,\"gap_median_mm\":%.4f,\"gap_max_mm\":%.4f,\"speed_median_mm_s\":%.4f,"
                "\"floor_depth_max_mm\":%.4f,\"on_floor\":%d,\"broken\":%d}\n", speed.size(), gap.size(), median(gap), worst, median(speed), deepest, resting, broken);
}

// Сохраняем уже измеренные времена в порядке симуляции. Внутри таймера нет вывода.
inline void writeFrameTimes(const std::vector<double>& times) {
    const char* path = std::getenv("FRAME_TIMES_OUT");
    if (!path) return;
    std::FILE* file = std::fopen(path, "w");
    if (!file) throw std::runtime_error(std::string("Cannot open ") + path);
    for (size_t i = 0; i < times.size(); ++i) std::fprintf(file, "%zu,%.9f\n", i, times[i]);
    if (std::fclose(file) != 0) throw std::runtime_error(std::string("Cannot write ") + path);
}

inline void benchmark(const std::string& engine, const Simulate& simulate, const SceneSpec& given, int frames) {
    const SceneSpec scene = moved(given);
    simulate(scene, [&](const Step& step, const Read& read) {
        std::FILE* poses = std::getenv("POSES_OUT") ? std::fopen(std::getenv("POSES_OUT"), "w") : nullptr;
        std::FILE* sleep = std::getenv("SLEEP_OUT") ? std::fopen(std::getenv("SLEEP_OUT"), "w") : nullptr;
        double total = 0, worst = 0;
        std::vector<double> times; // время каждого кадра, мс: медиана и 95-й процентиль рядом со средним
        for (int frame = 0; frame < frames; ++frame) {
            const auto start = std::chrono::steady_clock::now();
            step(1.0 / 60);
            const double spent = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
            total += spent, worst = std::fmax(worst, spent), times.push_back(spent);
            if (std::getenv("TRACE")) printTrace(scene, frame, read());
            if (poses) { // позы тел этого кадра: начало и поворот тела сцены — строка на кадр
                for (const State& state : read()) std::fprintf(poses, "%.17g %.17g %.17g %.17g %.17g %.17g %.17g ", state.at.x, state.at.y, state.at.z, state.turn.w, state.turn.x, state.turn.y, state.turn.z);
                std::fputc('\n', poses);
            }
            if (sleep) { // сон подвижных тел этого кадра: спит ли (0/1), |v| мм/с, |ω| рад/с — строка на кадр
                const std::vector<State> now = read();
                for (size_t i = 0; i < scene.boxes.size(); ++i)
                    if (scene.boxes[i].density != 0) std::fprintf(sleep, "%d %.4g %.4g ", int(now[i].asleep), 1e3 * len(now[i].v), len(now[i].w));
                std::fputc('\n', sleep);
            }
        }
        writeFrameTimes(times);
        if (poses) std::fclose(poses);
        if (sleep) std::fclose(sleep);
        const std::vector<State> st = read();
        int bodies = 0, moved = 0;
        for (size_t i = 0; i < scene.boxes.size(); ++i)
            if (scene.boxes[i].density != 0) ++bodies, moved += std::hypot(st[i].at.x - scene.boxes[i].at.x, st[i].at.z - scene.boxes[i].at.z) > 0.05;
        std::printf("%-22s %s, тел %6d, кадров %d: %9.2f мс на кадр, наибольший %9.2f, ушли вбок > 5 см: %d\n", engine.c_str(), scene.name, bodies, frames,
                    total / frames, worst, moved);
        std::sort(times.begin(), times.end());
        std::printf("кадр, мс: медиана %.3f, 95 %% %.3f, 99 %% %.3f, наибольший %.3f, среднее %.3f\n", times[times.size() / 2], times[times.size() * 95 / 100],
                    times[times.size() * 99 / 100], worst, total / frames);
        if (std::strcmp(scene.key, "rain") == 0) printRainSink(scene, st);
        if (!scene.joints.empty()) printJointGap(scene, st);
    });
}

// SCENE=ключ в окружении — прогнать одну сцену (быстрая проверка; табло гоняет все).
// BENCH=сторона — вместо табло замер скорости на трёхмерной пирамиде (benchmark, 60 кадров); RAIN=кубов — на дожде (180 кадров:
// слои падают, оседают и стоят); SHAPES=тел — на дожде сложных тел из выпуклых оболочек (180 кадров); RINGS=звеньев — на цепи колец
// сцены окна «цепь и чайники» (ringChain); TORUS_CHAIN=секунд — цепь из торов сцены chain (torusChainRun); EDITOR_SCENE=файл — на сцене, выгруженной фасадом окна (editorScene); SLEEP_OUT=файл — сон и скорость подвижных тел по кадрам; POSES_OUT=файл —
// позы тел каждого кадра замера (время кадра тогда не в счёт). FRAMES=кадров — другая
// длина замера дождя; TRACE=1 — строка следа на каждый кадр (printTrace); LEDGE=вылет_мм — куб у края уступа (ledge);
// VARIANT=номер вместе со SCENE — тот же замер на одном варианте сцены табло; YAW_DEG — размах поворота его слоёв;
// LANDING=м/с — куб падает на стопку с этой скоростью (landing); HEAVY=1 — тонна на пяти кубах по килограмму (heavyOnLight);
// FREE=кубов — рой без неподвижных тел (swarm), GRAVITY=м/с² — тяжесть любой сцены (0 — замкнутая система); CHAINS=звеньев — цепи на
// шарнирах над полом (chains). SHIFT_M, TURN, RENUMBER — та же сцена после симметрии (moved). ROBOT=имя — робот против точного
// ответа (robot, robotRun).
inline void compare(const std::string& engine, const Simulate& simulate) {
    if (const char* side = std::getenv("BENCH")) return benchmark(engine, simulate, pyramid3d(std::atoi(side)), 60);
    const char* length = std::getenv("FRAMES");
    const int frames = length ? std::atoi(length) : 180;
    if (const char* count = std::getenv("RAIN")) return benchmark(engine, simulate, rain(std::atoi(count)), frames);
    if (const char* count = std::getenv("SHAPES")) return benchmark(engine, simulate, shapesRain(std::atoi(count)), frames);
    if (const char* links = std::getenv("RINGS")) return benchmark(engine, simulate, ringChain(std::atoi(links)), frames);
    if (const char* seconds = std::getenv("TORUS_CHAIN")) return torusChainRun(engine, simulate, std::atof(seconds));
    if (const char* path = std::getenv("EDITOR_SCENE")) return benchmark(engine, simulate, editorScene(path), frames);
    if (const char* reach = std::getenv("LEDGE")) return benchmark(engine, simulate, ledge(0.001 * std::atof(reach)), frames);
    if (const char* count = std::getenv("FREE")) return benchmark(engine, simulate, swarm(std::atoi(count)), frames);
    if (const char* count = std::getenv("CHAINS")) return benchmark(engine, simulate, chains(std::atoi(count)), frames);
    if (const char* speed = std::getenv("LANDING")) return benchmark(engine, simulate, landing(std::atof(speed)), frames);
    if (const char* speed = std::getenv("BRICKS")) return benchmark(engine, simulate, fallingBricks(std::atof(speed)), frames);
    if (std::getenv("HEAVY")) return benchmark(engine, simulate, heavyOnLight(), frames);
    if (const char* name = std::getenv("ROBOT")) return robotRun(engine, simulate, robot(name), frames);
    const char* only = std::getenv("SCENE");
    const bool reordered = std::getenv("TURN") || std::getenv("RENUMBER");
    for (const SceneSpec& scene : scenes()) {
        if ((only && std::strcmp(only, scene.key) != 0) || (reordered && !scene.joints.empty())) continue;
        if (const char* which = std::getenv("VARIANT")) return benchmark(engine, simulate, variant(scene, std::atoi(which)), frames);
        std::vector<Outcome> runs;
        std::uint64_t hash = 14695981039346656037ull;
        for (int k = 0; k < kVariants; ++k) {
            const SceneSpec s = moved(variant(scene, k));
            simulate(s, [&](const Step& step, const Read& read) { runs.push_back(play(s, step, read, hash)); });
        }
        printRow(engine, scene, runs, hash);
    }
}
