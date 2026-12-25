#pragma once
// Сцены массового режима M2 — общие для прибора gpu-cubes и окна gpu-show: дождь кубов в ящик, одна колонна, пирамида
// сравнения с Box3D, дождь сложных тел (KP_SCENE=shapes), цепи на шарнирах (KP_SCENE=chains, только окно), машинки на
// моторных колёсах и подъёмники на ползунах (KP_SCENE=cars, только окно), силы и ведомые тела (KP_SCENE=forces). Сдвиг кубов
// вбок — KP_JITTER_MM (по умолчанию 5 мм).

#include "CubeBodies.h"
#include "CubeSystem.h"

#include <body/CompoundBodyBuilder.h>
#include <joints/HingeJoint.h>
#include <joints/SliderJoint.h>
#include <math/Matrix3x3.h>
#include <math/math_functions.h>
#include <world/World.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <memory>
#include <vector>

namespace kp::gpu::scenes {

// Сцена: бруски (boxes) или тела движка (bodies — сложные тела, с ними и сочленения joints); cubes — подвижных тел.
struct Scene {
    std::vector<CubeSystem::Box> boxes;
    std::vector<Body> bodies;
    JointSet joints;
    std::vector<int> led; // ведомые тела: без массы, скорость им задают снаружи
    CubeSystem::Settings settings;
    size_t cubes = 0;
    std::function<void(CubeSystem&, int)> everyFrame; // что сцена делает перед кадром с этим номером (приводы на ходу); пусто — ничего
};

inline std::unique_ptr<CubeSystem> systemOf(const Scene& scene) {
    return scene.bodies.empty() ? std::make_unique<CubeSystem>(scene.boxes, scene.settings) : std::make_unique<CubeSystem>(scene.bodies, scene.settings, scene.joints, scene.led);
}

// Тело сцены в позе и со скоростью массового режима: место, поворот, импульс и момент импульса — как у тела процессора.
// Неподвижное тело без движения извне не меняется.
inline void copyMotion(const CubeSystem::State& s, Body& body) {
    if (body.isStatic() && !isDriven(body)) return;
    body.position = {s.position[0], s.position[1], s.position[2]}, body.orientation = {s.orientation[0], s.orientation[1], s.orientation[2], s.orientation[3]};
    if (body.isStatic()) return;
    const Vector3 velocity{s.velocity[0], s.velocity[1], s.velocity[2]}, spin{s.spin[0], s.spin[1], s.spin[2]}, inverse = body.mass.inverseInertia;
    const Vector3 local = body.orientation.rotateInverse(spin);
    const auto moment = [](Real w, Real i) { return i > 0 ? w / i : Real(0); };
    body.linearMomentum = (1 / body.mass.inverseMass) * velocity;
    body.angularMomentum = body.orientation.rotate({moment(local.x, inverse.x), moment(local.y, inverse.y), moment(local.z, inverse.z)});
}

// Импульс точке захвата мышью за кадр h, с: J = −s K⁻¹ (v + β C), K = m⁻¹ E − [r]ₓ I⁻¹ [r]ₓ — мягкая связь Box3D (b3MouseJoint,
// b3MakeSoft, 5 Гц, затухание 0,7); C — уход точки от цели target, м, v — скорость точки, м/с; local — точка в осях тела. Не больше
// 50 весов тела за кадр, как предел силы мыши Box3D. Импульсом раз за кадр — устойчиво при любой массе и плече: пружина 8 Гц
// за кадр 1/60 с раскачивалась бы.
inline CubeBodies::Wrench mouseImpulse(CubeSystem& system, int index, const Body& body, Vector3 local, Vector3 target, Real h) {
    const CubeSystem::State& s = system.bodies().states()[size_t(index)];
    const Quaternion q{s.orientation[0], s.orientation[1], s.orientation[2], s.orientation[3]};
    const Vector3 r = q.rotate(local), point = Vector3{s.position[0], s.position[1], s.position[2]} + r;
    const Vector3 speed = Vector3{s.velocity[0], s.velocity[1], s.velocity[2]} + Vector3{s.spin[0], s.spin[1], s.spin[2]}.cross(r);
    const Real inverseMass = body.mass.inverseMass;
    const auto column = [&](Vector3 e) { return inverseMass * e + q.rotate(body.mass.inverseInertia.scaled(q.rotateInverse(r.cross(e)))).cross(r); };
    const Matrix3x3 k = Matrix3x3::fromColumns(column({1, 0, 0}), column({0, 1, 0}), column({0, 0, 1}));
    const Real omega = 2 * Real(3.14159265358979) * 5, zeta = Real(0.7), a1 = 2 * zeta + h * omega, a2 = h * omega * a1, massScale = a2 / (1 + a2);
    Vector3 impulse = -massScale * (k.inverse() * (speed + (omega / a1) * (point - target)));
    const Real most = 50 * Real(9.81) * h / inverseMass, length = impulse.length();
    if (length > most) impulse = (most / length) * impulse;
    return system.bodies().wrenchAt(index, impulse, point);
}

// Центры подвижных тел в начале — от них уход тел.
inline std::vector<Vector3> startOf(const Scene& scene) {
    std::vector<Vector3> start;
    for (size_t i = 0; i < scene.cubes; ++i)
        start.push_back(scene.bodies.empty() ? Vector3{scene.boxes[i].position[0], scene.boxes[i].position[1], scene.boxes[i].position[2]} : scene.bodies[i].position);
    return start;
}

inline CubeSystem::Box boxOf(float hx, float hy, float hz, float x, float y, float z, float density) {
    CubeSystem::Box box;
    box.half[0] = hx, box.half[1] = hy, box.half[2] = hz, box.position[0] = x, box.position[1] = y, box.position[2] = z, box.density = density;
    return box;
}

// Сдвиг куба i вбок, м: от −jitter до jitter, повторяемо.
inline float jitterOf(int i) {
    const char* mm = std::getenv("KP_JITTER_MM");
    return (mm ? float(std::atof(mm)) : 5.0f) / 5000 * float(i % 11 * 7919 % 11 - 5); // = i · 7919 mod 11 без переполнения int
}

// Зазор между слоями кубов сцены (над полом на 0,06 м) — в lift раз: кубы падают выше и бьются быстрее (окно gpu-show, KP_LIFT у
// gpu-cubes); 1 — как есть.
inline void liftLayers(Scene& scene, float lift) {
    for (size_t i = 0; i < scene.boxes.size() && i < scene.cubes; ++i) scene.boxes[i].position[1] = 0.06f + lift * (scene.boxes[i].position[1] - 0.06f);
}

// Касание штатной сцены в массовом режиме — пружина: частота, Гц, и доля критического затухания.
constexpr float kContactHertz = 60, kContactDamping = 10;

// Мир движка процессора (штатная сцена окна) в массовом режиме: тела, сочленения и тяжесть как есть, движимые извне тела — ведомые.
inline Scene sceneOf(const kp::World& world) {
    Scene scene;
    scene.bodies = world.bodies(), scene.joints = world.joints();
    float* gravity = scene.settings.gravity;
    gravity[0] = float(world.gravity.x), gravity[1] = float(world.gravity.y), gravity[2] = float(world.gravity.z);
    for (size_t i = 0; i < scene.bodies.size(); ++i) {
        if (kp::isDriven(scene.bodies[i])) scene.led.push_back(int(i));
        scene.cubes += scene.bodies[i].isStatic() ? 0 : 1;
    }
    return scene;
}

// Дождь: кубы с ребром 10 см решёткой падают в ящик — пол и четыре стенки толщиной 0,5 м. apron — ширина земли вокруг ящика, м,
// вровень с его дном: куб, выброшенный взрывом за стенку, ложится на неё, а не падает вечно; ноль — земли нет.
inline Scene rain(int count, int layers, float apron) {
    Scene scene;
    const int side = int(std::ceil(std::sqrt(double(count) / layers)));
    const float pitch = 0.13f, half = pitch * float(side) / 2 + 0.5f, height = 0.2f + pitch * float(count / (side * side) + 2), wall = 0.25f;
    for (int i = 0; i < count; ++i) {
        const int x = i % side, z = i / side % side, y = i / (side * side);
        const float jitter = jitterOf(i);
        scene.boxes.push_back(boxOf(0.05f, 0.05f, 0.05f, pitch * float(x - side / 2) + jitter, 0.06f + pitch * float(y), pitch * float(z - side / 2) - jitter, 1000));
    }
    scene.cubes = scene.boxes.size();
    scene.boxes.push_back(boxOf(half + 2 * wall, wall, half + 2 * wall, 0, -wall, 0, 0));
    for (const float sign : {-1.0f, 1.0f})
        scene.boxes.push_back(boxOf(wall, height / 2, half, sign * (half + wall), height / 2, 0, 0)), scene.boxes.push_back(boxOf(half, height / 2, wall, 0, height / 2, sign * (half + wall), 0));
    if (apron > 0) scene.boxes.push_back(boxOf(half + 2 * wall + apron, wall, half + 2 * wall + apron, 0, -3 * wall, 0, 0));
    return scene;
}

// Колонна дождя без соседей: count кубов с ребром 10 см через 3 см друг над другом, со сдвигами вбок, как у дождя.
inline Scene column(int count) {
    Scene scene;
    for (int i = 0; i < count; ++i) scene.boxes.push_back(boxOf(0.05f, 0.05f, 0.05f, jitterOf(i), 0.06f + 0.13f * float(i), -jitterOf(i), 1000));
    scene.cubes = scene.boxes.size();
    scene.boxes.push_back(boxOf(2, 0.25f, 2, 0, -0.25f, 0, 0));
    return scene;
}

// Пирамида pyramid3d сравнения с Box3D (validation/engines/common.h): кубы с ребром 40 см, каждый лежит на четырёх нижних,
// трение 0,5 — как у Box3D в сравнении.
inline Scene pyramid(int side) {
    Scene scene;
    const float edge = 0.4f, reach = std::max(5.0f, edge * float(side) / 2 + 1);
    for (int level = 0; level < side; ++level)
        for (int i = 0; i < side - level; ++i)
            for (int k = 0; k < side - level; ++k) {
                const float middle = float(side - level - 1) / 2;
                scene.boxes.push_back(boxOf(edge / 2, edge / 2, edge / 2, edge * (float(i) - middle), edge / 2 + edge * float(level), edge * (float(k) - middle), 1000));
            }
    scene.cubes = scene.boxes.size();
    scene.boxes.push_back(boxOf(reach, 0.5f, reach, 0, -0.5f, 0, 0));
    for (CubeSystem::Box& box : scene.boxes) box.friction = 0.5f;
    return scene;
}

// --- Сложные тела: невыпуклые, из выпуклых кусков (CompoundBodyBuilder — тот же код, что у CPU) ---

// Табурет: сиденье 30 × 5 × 30 см на четырёх ножках 5 × 20 × 5 см — пять кусков, сосна 600 кг/м³.
inline Body stool() {
    std::vector<Body> pieces{Body::box({0.15, 0.025, 0.15}, 600, {0, 0.225, 0})};
    for (const Real x : {Real(-0.12), Real(0.12)})
        for (const Real z : {Real(-0.12), Real(0.12)}) pieces.push_back(Body::box({0.025, 0.1, 0.025}, 600, {x, 0.1, z}));
    return CompoundBodyBuilder::compound(pieces);
}

// Ёж: три бруска 40 × 6 × 6 см крест-накрест вдоль трёх осей — три куска; цепляется за соседей.
inline Body jack() {
    return CompoundBodyBuilder::compound({Body::box({0.2, 0.03, 0.03}, 1000), Body::box({0.03, 0.2, 0.03}, 1000), Body::box({0.03, 0.03, 0.2}, 1000)});
}

// Уголок «Г»: брусок 30 × 6 × 10 см и стойка 6 × 24 × 10 см над его концом — два куска.
inline Body corner() {
    return CompoundBodyBuilder::compound({Body::box({0.15, 0.03, 0.05}, 1000, {0, 0.03, 0}), Body::box({0.03, 0.12, 0.05}, 1000, {-0.12, 0.18, 0})});
}

// Тор: круг радиуса 4 см (восьмиугольник) вокруг оси на расстоянии 11 см — 12 клиньев по 16 вершин, без приближения
// (CompoundBodyBuilder::revolved).
inline Body torus() {
    std::vector<std::pair<Real, Real>> circle;
    for (int k = 0; k < 8; ++k) {
        const SinCos turn = sinCos(2 * kPi * Real(k) / 8);
        circle.emplace_back(Real(0.11) + Real(0.04) * turn.cos, Real(0.04) * turn.sin);
    }
    return CompoundBodyBuilder::revolved({circle}, 12, 1000);
}

// Дождь сложных тел: count тел четырёх видов по очереди — табурет, ёж, уголок, тор — решёткой с шагом 55 см в layers слоёв,
// каждое повёрнуто по-своему; падают в ящик, как кубы дождя. Копии одного тела делят формы кусков. seed — другой набор
// поворотов: у куч с близким числом тел решётка общая и первые тела лежат одинаково, разброс дают зёрна, а не числа тел.
inline Scene shapes(int count, int layers, int seed = 0) {
    const Body kinds[] = {stool(), jack(), corner(), torus()};
    Scene scene;
    const int side = int(std::ceil(std::sqrt(double(count) / layers)));
    const Real pitch = 0.55, half = pitch * Real(side) / 2 + 0.5, height = 1 + pitch * Real(count / (side * side) + 2), wall = 0.25;
    for (int i = 0; i < count; ++i) {
        const int x = i % side, z = i / side % side, y = i / (side * side);
        Body body = kinds[i % 4];
        body.position = {pitch * Real(x - side / 2), Real(0.4) + pitch * Real(y), pitch * Real(z - side / 2)};
        const int t = i + 1009 * seed;
        body.orientation = Quaternion::fromRotationVector({Real(0.37) * Real(t % 7), Real(0.61) * Real(t % 11), Real(0.23) * Real(t % 5)}) * body.orientation;
        scene.bodies.push_back(body);
    }
    scene.cubes = scene.bodies.size();
    scene.bodies.push_back(Body::box({half + 2 * wall, wall, half + 2 * wall}, 0, {0, -wall, 0}));
    for (const Real sign : {Real(-1), Real(1)})
        scene.bodies.push_back(Body::box({wall, height / 2, half}, 0, {sign * (half + wall), height / 2, 0})),
            scene.bodies.push_back(Body::box({half, height / 2, wall}, 0, {0, height / 2, sign * (half + wall)}));
    scene.settings.substeps = 8, scene.settings.contactHertz = 60, scene.settings.staticHertz = 120;
    return scene;
}

// Цепи: решётка цепей из пяти брусков 20 × 6 × 6 см на шарнирах (ось z) под общим потолком; отпущены прямыми под углом 30° к
// отвесу и качаются, цепь длиной 1 м висит в 0,95 м над полом — нижнее звено ложится на пол. Та же сцена, что CHAINS у программ
// сравнения (validation/engines/common.h).
inline Scene chains(int count) {
    Scene scene;
    const int links = 5, side = int(std::ceil(std::sqrt(double(count) / links))), ceiling = side * side * links + 1;
    const Real reach = Real(0.25) * side / 2 + Real(1.5), top = 0.95, angle = kPi / 6;
    const SinCos tilt = sinCos(angle);
    const Vector3 along{tilt.sin, -tilt.cos, 0};
    std::vector<Vector3> anchors; // верхний конец каждого звена: шарнир к прошлому звену, у первого — к потолку
    for (int c = 0; c < side * side; ++c) {
        const Vector3 hook{Real(0.25) * (c % side - side / 2), top, Real(0.12) * (c / side - side / 2)};
        for (int k = 0; k < links; ++k) {
            anchors.push_back(hook + (Real(0.2) * k) * along);
            scene.bodies.push_back(Body::box({0.1, 0.03, 0.03}, 1000, anchors.back() + Real(0.1) * along));
            scene.bodies.back().orientation = Quaternion::fromRotationVector({0, 0, angle - kPi / 2});
        }
    }
    scene.cubes = scene.bodies.size();
    scene.bodies.push_back(Body::box({reach, 0.25, reach}, 0, {0, -0.25, 0})), scene.bodies.push_back(Body::box({reach, 0.05, reach}, 0, {0, top + Real(0.05), 0}));
    for (int body = 0; body < int(scene.cubes); ++body) {
        const int above = body % links == 0 ? ceiling : body - 1;
        scene.joints.add(HingeJoint(above, scene.bodies[size_t(above)], body, scene.bodies[size_t(body)], anchors[size_t(body)], {0, 0, 1}));
    }
    return scene;
}

// Колесо вокруг оси z: радиус 15 см, ширина 10 см. Малая оболочка массового режима (путь ядра с меньшей памятью нити,
// kHullVertices) — до 16 вершин, то есть восьмигранная призма: на таких колёсах машинка быстрее √(g R) = 1,2 м/с прыгает с
// грани на грань и едет на 20 % медленнее заданного. Пять призм рядом, повёрнутые на 0°, 15°, 30°, 15°, 0°, катятся как 24-гранник: уступ грани 1,3 мм вместо 11.
// Призмы записаны от наружной стороны колеса (outward = ±1 — куда она смотрит по z) к середине машинки: решатель обходит
// контакты одного тела в порядке записи, и опора колеса смещается к первым. У колёс, записанных одинаково, это уводит
// машинку вбок на 14 мм за метр (8 подшагов; 16 — 1,7 мм), у записанных зеркально — на 2 мм.
inline Body wheel(int outward) {
    std::vector<Body> slices;
    for (int k = 2; k >= -2; --k) {
        std::vector<Vector3> points;
        for (int corner = 0; corner < 8; ++corner) {
            const SinCos turn = sinCos(kPi / 12 * (2 - std::abs(k)) + kPi / 4 * corner);
            for (const Real side : {Real(-0.01), Real(0.01)}) points.push_back({Real(0.15) * turn.cos, Real(0.15) * turn.sin, side});
        }
        slices.push_back(Body::hull(points, 1000, {0, 0, Real(0.02) * outward * k}));
    }
    return CompoundBodyBuilder::compound(slices);
}

// Колёса двух бортов машинки: левый борт — со стороны −z.
struct Wheels {
    Body left = wheel(-1), right = wheel(1);
};

// Машинка в точке at: кузов и четыре колеса на шарнирах, привод держит скорость speed, м/с вдоль x, моментом до 20 Н·м.
inline void addCar(Scene& scene, const Wheels& wheels, Vector3 at, Real speed) {
    const size_t chassis = scene.bodies.size();
    scene.bodies.push_back(Body::box({0.4, 0.08, 0.2}, 500, at + Vector3{0, 0.25, 0}));
    for (const Real x : {Real(-0.28), Real(0.28)})
        for (const Real z : {Real(-0.27), Real(0.27)}) {
            scene.bodies.push_back(z < 0 ? wheels.left : wheels.right), scene.bodies.back().position = at + Vector3{x, 0.15, z};
            HingeJoint& axle = scene.joints.add(HingeJoint(int(chassis), scene.bodies[chassis], int(scene.bodies.size()) - 1, scene.bodies.back(), scene.bodies.back().position, {0, 0, 1}));
            axle.holdSpeed = true, axle.driveSpeed = -speed / Real(0.15), axle.driveStrength = 20;
        }
}

// Машинки и подъёмники — сочленения роботов: count / 15 дорожек, на каждой машинка едет на стенку из девяти лёгких кубов и
// каждые четыре секунды даёт задний ход (сзади — упор); у каждой четвёртой дорожки — площадка с кубами на ползуне по отвесу
// (ход 0…1,5 м), её привод меняет направление каждые три секунды. Приводы переключаются на ходу — CubeSystem::setDrive.
// Дорожки идут рядами через 26 м вдоль x, рядов столько, чтобы поле было примерно квадратным.
inline Scene cars(int count) {
    Scene scene;
    const Wheels wheels;
    const int lanes = std::max(1, count / 15), rows = std::max(1, int(std::sqrt(lanes / 24.0) + 0.5)), across = (lanes + rows - 1) / rows;
    std::vector<size_t> platforms;
    for (int lane = 0; lane < lanes; ++lane) {
        const Vector3 at{Real(26) * (lane / across - rows / 2), 0, Real(1.1) * (lane % across - across / 2)};
        addCar(scene, wheels, at + Vector3{-4, 0, 0}, Real(1.5) + Real(0.25) * (lane % 5));
        for (int k = 0; k < 9; ++k) scene.bodies.push_back(Body::box({0.1, 0.1, 0.1}, 200, at + Vector3{0, Real(0.1) + Real(0.2) * (k / 3), Real(0.2) * (k % 3 - 1)}));
        if (lane % 4 != 0) continue;
        platforms.push_back(scene.bodies.size()), scene.bodies.push_back(Body::box({0.4, 0.05, 0.4}, 500, at + Vector3{8.5, 0.1, 0}));
        for (int k = 0; k < 3; ++k) scene.bodies.push_back(Body::box({0.1, 0.1, 0.1}, 1000, at + Vector3{8.5, Real(0.25) + Real(0.2) * k, 0}));
    }
    scene.cubes = scene.bodies.size();
    scene.bodies.push_back(Body::box({Real(13) * rows, 0.25, Real(0.55) * across + 3}, 0, {Real(13) * (rows - 1 - 2 * (rows / 2)), -0.25, 0}));
    for (int row = 0; row < rows; ++row) // упор за каждым рядом: дальше назад машинки не уедут
        scene.bodies.push_back(Body::box({0.1, 0.2, Real(0.55) * across + 1}, 0, {Real(26) * (row - rows / 2) - Real(5.3), 0.2, 0}));
    std::vector<float> spins; // скорости приводов колёс, рад/с, в порядке сочленений; за ними в наборе идут ползуны площадок
    for (const Joint& axle : scene.joints) spins.push_back(float(axle.singleFreedom()->driveSpeed));
    for (const size_t platform : platforms) {
        SliderJoint& rail = scene.joints.add(SliderJoint(int(scene.cubes), scene.bodies[scene.cubes], int(platform), scene.bodies[platform], scene.bodies[platform].position, {0, 1, 0}));
        rail.lower = 0, rail.upper = 1.5, rail.holdSpeed = true, rail.driveSpeed = 0.5, rail.driveStrength = 3000;
    }
    scene.everyFrame = [spins, joints = int(scene.joints.size())](CubeSystem& system, int frame) {
        const int axles = int(spins.size());
        for (int joint = 0; frame % 240 == 0 && joint < axles; ++joint) system.setDrive(joint, true, frame / 240 % 2 ? -spins[size_t(joint)] : spins[size_t(joint)], 20);
        for (int joint = axles; frame % 180 == 0 && joint < joints; ++joint) system.setDrive(joint, true, frame / 180 % 2 ? -0.5f : 0.5f, 3000);
    };
    scene.settings.substeps = 8, scene.settings.contactHertz = 60, scene.settings.staticHertz = 120;
    return scene;
}

// Силы и ведомые тела — правки тел между шагами (CubeBodies): count / 11 площадок. На каждой: брусок-дрон висит на четырёх
// силах в точках винтов (передние каждые полсекунды то сильнее, то слабее на 2 % — дрон качается); ведомый толкатель ходит
// взад-вперёд сквозь стенку из шести лёгких кубов; ведомая площадка с двумя кубами ходит вверх-вниз и вращается — её каждый
// кадр ведут в позу; верхнему кубу стенки каждые полторы секунды — импульс вверх; на 200-м кадре кубы площадки переносятся
// на полметра выше. Тела с массой — в начале сцены, по девять на площадку; за ними ведомые, по два; последним — пол.
inline Scene forces(int count) {
    Scene scene;
    const int groups = std::max(1, count / 11), across = std::max(1, int(std::sqrt(groups / 2.0) + 0.5));
    const auto at = [=](int g) { return Vector3{Real(6) * (g % across - across / 2), 0, Real(3) * (g / across - groups / across / 2)}; };
    for (int g = 0; g < groups; ++g) {
        scene.bodies.push_back(Body::box({0.2, 0.04, 0.2}, 500, at(g) + Vector3{0, 2, 1}));
        for (int k = 0; k < 6; ++k) scene.bodies.push_back(Body::box({0.1, 0.1, 0.1}, 200, at(g) + Vector3{0, Real(0.1) + Real(0.2) * (k / 3), Real(0.2) * (k % 3 - 1)}));
        for (int k = 0; k < 2; ++k) scene.bodies.push_back(Body::box({0.1, 0.1, 0.1}, 1000, at(g) + Vector3{2, Real(0.2) + Real(0.2) * k, 0}));
    }
    scene.cubes = scene.bodies.size();
    for (int g = 0; g < groups; ++g) {
        scene.led.push_back(int(scene.bodies.size())), scene.bodies.push_back(Body::box({0.1, 0.2, 0.3}, 0, at(g) + Vector3{-1, 0.21, 0}));
        scene.led.push_back(int(scene.bodies.size())), scene.bodies.push_back(Body::box({0.3, 0.05, 0.3}, 0, at(g) + Vector3{2, 0.05, 0}));
    }
    scene.bodies.push_back(Body::box({Real(3) * across + 4, 0.25, Real(1.5) * (groups / across) + 4}, 0, {0, -0.25, 0}));
    scene.everyFrame = [groups, at, massive = int(scene.cubes), weight = Real(9.81) / scene.bodies[0].mass.inverseMass](CubeSystem& system, int frame) {
        CubeBodies& bodies = system.bodies();
        const Real rise = 1 - Real(std::abs((frame + 1) % 360 - 180)) / 180; // площадка: вверх на метр и вниз за шесть секунд
        for (int g = 0; g < groups; ++g) {
            const int drone = 9 * g, pusher = massive + 2 * g, lift = pusher + 1;
            const CubeSystem::State& s = bodies.states()[size_t(drone)];
            const Quaternion turn{s.orientation[0], s.orientation[1], s.orientation[2], s.orientation[3]};
            for (const Real x : {Real(-0.15), Real(0.15)})
                for (const Real z : {Real(-0.15), Real(0.15)}) {
                    const Real share = x > 0 ? (frame / 30 % 2 ? Real(1.02) : Real(0.98)) : 1;
                    bodies.applyForce(drone, bodies.wrenchAt(drone, {0, share * weight / 4, 0}, Vector3{s.position[0], s.position[1], s.position[2]} + turn.rotate({x, 0, z})));
                }
            if (frame % 120 == 0) bodies.setVelocity(pusher, {frame / 120 % 2 ? Real(-0.5) : Real(0.5), 0, 0}, {});
            bodies.leadTo(lift, at(g) + Vector3{2, Real(0.05) + rise, 0}, Quaternion::fromRotationVector({0, Real(0.2) * (frame + 1) / 60, 0}), Real(1) / 60);
            if (frame % 90 == 0) bodies.applyImpulse(drone + 6, {{0, Real(3.2), 0}, {0, Real(0.01), 0}});
            for (int cube = drone + 7; frame == 200 && cube < drone + 9; ++cube) {
                const CubeSystem::State& c = bodies.states()[size_t(cube)];
                bodies.setPose(cube, {c.position[0], c.position[1] + Real(0.5), c.position[2]}, {c.orientation[0], c.orientation[1], c.orientation[2], c.orientation[3]});
            }
        }
    };
    return scene;
}

} // namespace kp::gpu::scenes
