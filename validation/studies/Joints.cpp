// Прибор сочленений (клетка В7): сцена с точным ответом на каждый вид сочленения, в точном и основном шаге.
//   study-joints [номер]    строка JSON на мерку: вид, шаг, мерка, значение, допуск; номер — только один вид (с нуля, по
//                           списку kKinds); KP_THREADS — число потоков пула,
//                           KP_HERTZ — кадров в секунду (60): по нему видно, какая ошибка уходит с шагом времени
// Мерки трёх родов: разрыв связи (точка или ось ушла из сочленения), движение против формулы или Рунге — Кутты,
// сохраняемая величина (энергия, момент импульса). Допуски записаны до первого прогона (2026-12-04): разрыв — 0,01 мм
// и 1e-5 рад, движение — 1 % пройденного (для угла маятника — 0,01 рад), сохранение — 1 %.
#include <math/WorkerPool.h>
#include <world/World.h>
#include <world/WorldJoints.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace {
using namespace kp;

constexpr Real kGap = Real(1e-5), kMotion = Real(1e-2), kKept = Real(1e-2), kG = Real(9.81);
int hertz = 60; // кадров в секунду (KP_HERTZ)

struct Reading { const char* metric; Real value, tolerance; };
using Readings = std::vector<Reading>;

World worldOf(bool fast, Vector3 gravity) {
    World world;
    world.method = fast ? StepMethod::Realtime : StepMethod::Exact, world.gravity = gravity;
    return world;
}
Real massOf(const Body& b) { return 1 / b.mass.inverseMass; }
Real energyOf(const Body& b) { return kineticEnergyOf(b) + kG * b.position.y * massOf(b); }
// Момент импульса тела вокруг начала координат: r × p + L.
Vector3 momentumAbout(const Body& b) { return b.position.cross(b.linearMomentum) + b.angularMomentum; }
// Момент импульса вращения со скоростью w для тела, оси которого совпадают с осями мира.
Vector3 spinOf(const Body& b, Vector3 w) { return {w.x / b.mass.inverseInertia.x, w.y / b.mass.inverseInertia.y, w.z / b.mass.inverseInertia.z}; }
Real turnOf(Quaternion q) { return 2 * std::atan2(Vector3{q.x, q.y, q.z}.length(), std::fabs(q.w)); }

// Маятник θ'' = −k sin θ, отпущенный из покоя под углом start: угол через time секунд. Рунге — Кутта, шаг 10 мкс.
Real pendulum(Real k, Real start, Real time) {
    const Real dt = Real(1e-5);
    Real angle = start, speed = 0;
    for (Real at = 0; at < time - dt / 2; at += dt) {
        const Real a1 = -k * std::sin(angle), v2 = speed + dt / 2 * a1, a2 = -k * std::sin(angle + dt / 2 * speed);
        const Real v3 = speed + dt / 2 * a2, a3 = -k * std::sin(angle + dt / 2 * v2), v4 = speed + dt * a3, a4 = -k * std::sin(angle + dt * v3);
        angle += dt / 6 * (speed + 2 * v2 + 2 * v3 + v4), speed += dt / 6 * (a1 + 2 * a2 + 2 * a3 + a4);
    }
    return angle;
}

// Шарнир: брусок на оси в торце отпущен горизонтально — физический маятник, θ'' = −g d / ((hx² + hy²)/3 + d²) sin θ.
Readings hinge(bool fast) {
    World world = worldOf(fast, {0, -kG, 0});
    const Vector3 half{Real(0.2), Real(0.02), Real(0.02)};
    const BodyId base = world.addBody(Body{}), rod = world.addBody(Body::box(half, 1000, {half.x, 0, 0}));
    addHinge(world, base, rod, {}, {0, 0, 1});
    const Real start = energyOf(world.body(rod));
    Real gap = 0, drift = 0, side = 0;
    for (int i = 0; i < 2 * hertz; ++i) {
        world.step(Real(1) / hertz);
        const Body& b = world.body(rod);
        gap = std::max(gap, b.pose().point({-half.x, 0, 0}).length()), drift = std::max(drift, std::fabs(energyOf(b) - start)), side = std::max(side, std::fabs(b.position.z));
    }
    const Body& b = world.body(rod);
    const Real exact = pendulum(kG * half.x / ((half.x * half.x + half.y * half.y) / 3 + half.x * half.x), kPi / 2, 2);
    return {{"разрыв точки, м", gap, kGap}, {"уход из плоскости, м", side, kGap}, {"угол через 2 с против Рунге — Кутты, рад", std::fabs(std::atan2(b.position.x, -b.position.y) - exact), kMotion},
            {"энергия, доля m g d", drift / (kG * half.x * massOf(b)), kKept}};
}

// Шаровое: тот же брусок пущен вбок. Тяжесть не даёт момента вокруг вертикали, поэтому L_y вокруг точки подвеса постоянен.
Readings ball(bool fast) {
    World world = worldOf(fast, {0, -kG, 0});
    const Vector3 half{Real(0.2), Real(0.02), Real(0.02)};
    const Real spin = 2;
    Body rod = Body::box(half, 1000, {half.x, 0, 0});
    rod.linearMomentum = {0, 0, spin * half.x * massOf(rod)}, rod.angularMomentum = spinOf(rod, {0, -spin, 0}); // точка подвеса стоит
    const BodyId base = world.addBody(Body{}), id = world.addBody(rod);
    addBallJoint(world, base, id, {});
    const Real energy = energyOf(world.body(id)), about = momentumAbout(world.body(id)).y;
    Real gap = 0, drift = 0, turn = 0;
    for (int i = 0; i < 2 * hertz; ++i) {
        world.step(Real(1) / hertz);
        const Body& b = world.body(id);
        gap = std::max(gap, b.pose().point({-half.x, 0, 0}).length()), drift = std::max(drift, std::fabs(energyOf(b) - energy)), turn = std::max(turn, std::fabs(momentumAbout(b).y - about));
    }
    return {{"разрыв точки, м", gap, kGap}, {"момент импульса вокруг вертикали, доля", turn / std::fabs(about), kKept}, {"энергия, доля m g d", drift / (kG * half.x * massOf(rod)), kKept}};
}

// Сварка: два бруска летят без тяжести и кувыркаются как одно тело — скорости заданы полем ω × (r − c).
Readings weld(bool fast) {
    World world = worldOf(fast, {});
    Body a = Body::box({Real(0.1), Real(0.05), Real(0.05)}, 1000), b = Body::box({Real(0.05), Real(0.1), Real(0.05)}, 1000, {Real(0.3), 0, 0});
    const Vector3 spin{1, 2, Real(0.5)}, centre = (massOf(b) / (massOf(a) + massOf(b))) * b.position;
    for (Body* body : {&a, &b}) body->linearMomentum = massOf(*body) * spin.cross(body->position - centre), body->angularMomentum = spinOf(*body, spin);
    const BodyId ia = world.addBody(a), ib = world.addBody(b);
    addWeld(world, ia, ib, {Real(0.15), 0, 0});
    const auto total = [&] { return momentumAbout(world.body(ia)) + momentumAbout(world.body(ib)); };
    const auto energy = [&] { return kineticEnergyOf(world.body(ia)) + kineticEnergyOf(world.body(ib)); };
    const Vector3 about = total();
    const Real start = energy();
    Real gap = 0, twist = 0, drift = 0, turn = 0;
    for (int i = 0; i < 2 * hertz; ++i) {
        world.step(Real(1) / hertz);
        const Body &p = world.body(ia), &q = world.body(ib);
        gap = std::max(gap, (p.pose().point({Real(0.15), 0, 0}) - q.pose().point({Real(-0.15), 0, 0})).length());
        twist = std::max(twist, turnOf(p.orientation * q.orientation.conjugate()));
        drift = std::max(drift, std::fabs(energy() - start)), turn = std::max(turn, (total() - about).length());
    }
    return {{"разрыв точки, м", gap, kGap}, {"взаимный поворот, рад", twist, kGap}, {"момент импульса, доля", turn / about.length(), kKept}, {"энергия, доля", drift / start, kKept}};
}

// Ползун и цилиндрическое: куб на оси под 30° к горизонту, ход s = ½ g sin α t²; у цилиндрического ещё вращение φ = ω₀ t.
Readings incline(bool fast, bool turning) {
    World world = worldOf(fast, {0, -kG, 0});
    const Vector3 axis{std::sqrt(Real(3)) / 2, Real(-0.5), 0};
    const Real spin = 3;
    Body cube = Body::box({Real(0.05), Real(0.05), Real(0.05)}, 1000);
    if (turning) cube.angularMomentum = (spin / cube.mass.inverseInertia.x) * axis;
    const BodyId base = world.addBody(Body{}), id = world.addBody(cube);
    if (turning) world.addJoint<CylindricalJoint>(base, id, Vector3{}, axis);
    else addSlider(world, base, id, {}, axis);
    Real side = 0, tilt = 0;
    for (int i = 0; i < hertz; ++i) {
        world.step(Real(1) / hertz);
        const Body& b = world.body(id);
        const Vector3 turn{b.orientation.x, b.orientation.y, b.orientation.z};
        side = std::max(side, (b.position - b.position.dot(axis) * axis).length()), tilt = std::max(tilt, 2 * (turn - turn.dot(axis) * axis).length());
    }
    const Body& b = world.body(id);
    const Real travel = kG / 4; // ½ g sin 30° · (1 с)²
    Readings out{{"уход с оси, м", side, kGap}, {"наклон поперёк оси, рад", tilt, kGap}, {"ход за 1 с, доля", std::fabs(b.position.dot(axis) - travel) / travel, kMotion}};
    if (turning) out.push_back({"поворот вокруг оси за 1 с, доля", std::fabs(turnOf(b.orientation) - spin) / spin, kMotion});
    return out;
}
Readings slider(bool fast) { return incline(fast, false); }
Readings cylindrical(bool fast) { return incline(fast, true); }

// Расстояние: тяга от неподвижной точки к центру масс куба — математический маятник, θ'' = −(g / L) sin θ.
Readings distance(bool fast) {
    World world = worldOf(fast, {0, -kG, 0});
    const Real length = Real(0.5);
    const BodyId base = world.addBody(Body{}), id = world.addBody(Body::box({Real(0.05), Real(0.05), Real(0.05)}, 1000, {length, 0, 0}));
    addDistance(world, base, {}, id, {length, 0, 0});
    const Real start = energyOf(world.body(id));
    Real gap = 0, drift = 0;
    for (int i = 0; i < 2 * hertz; ++i) {
        world.step(Real(1) / hertz);
        gap = std::max(gap, std::fabs(world.body(id).position.length() - length)), drift = std::max(drift, std::fabs(energyOf(world.body(id)) - start));
    }
    const Body& b = world.body(id);
    return {{"длина тяги, м", gap, kGap}, {"угол через 2 с против Рунге — Кутты, рад", std::fabs(std::atan2(b.position.x, -b.position.y) - pendulum(kG / length, kPi / 2, 2)), kMotion},
            {"энергия, доля m g L", drift / (kG * length * massOf(b)), kKept}};
}

// Кардан: ведущий вал вдоль x вращают извне, ведомый — под углом β к нему на своём шарнире. Палец ведущего p₁ и палец
// ведомого p₂ обязаны быть перпендикулярны, откуда угол ведомого tg φ₂ = tg φ₁ / cos β (неравномерность кардана).
Readings cardan(bool fast) {
    World world = worldOf(fast, {});
    const Real bend = kPi / 6, speed = 2;
    const Vector3 half{Real(0.1), Real(0.02), Real(0.02)}, along{std::cos(bend), std::sin(bend), 0}, across = along.cross({0, 0, 1});
    Body in = Body::box(half, 0, {-half.x, 0, 0}), driven = Body::box(half, 1000, half.x * along);
    in.drivenSpin = {speed, 0, 0}, driven.orientation = Quaternion::fromRotationVector({0, 0, bend});
    const BodyId base = world.addBody(Body{}), a = world.addBody(in), b = world.addBody(driven);
    addHinge(world, base, b, world.body(b).position, along);
    addCardan(world, a, b, {}, {1, 0, 0}, {0, 1, 0});
    Real gap = 0, pins = 0, worst = 0;
    for (int i = 0; i < 16 * hertz / 5; ++i) { // 3,2 с — чуть больше оборота
        world.step(Real(1) / hertz);
        const Vector3 first = world.body(a).pose().direction({0, 1, 0}), second = world.body(b).pose().direction({0, 0, 1});
        const Real turned = std::atan2(first.z, first.y), exact = std::atan2(std::sin(turned), std::cos(bend) * std::cos(turned));
        worst = std::max(worst, std::fabs(std::remainder(std::atan2(second.dot(across), second.z) - exact, 2 * kPi)));
        pins = std::max(pins, std::fabs(first.dot(second))), gap = std::max(gap, world.body(b).pose().point({-half.x, 0, 0}).length());
    }
    return {{"разрыв точки, м", gap, kGap}, {"пальцы крестовины, отклонение от прямого угла", pins, kGap}, {"угол ведомого вала против формулы, рад", worst, kMotion}};
}

// Шестерни: момент τ на малом колесе из покоя, θ_A = ½ τ t² / (I_A + I_B (Z_A / Z_B)²), Z_A θ_A + Z_B θ_B = 0.
Readings gear(bool fast) {
    World world = worldOf(fast, {});
    const Vector3 shaft{0, 0, 1};
    const Real torque = Real(0.01), ratio = Real(17) / 31;
    const BodyId frame = world.addBody(Body{}), a = world.addBody(Body::sphere(Real(0.05), 1000)), b = world.addBody(Body::sphere(Real(0.1), 800, {Real(0.15), 0, 0}));
    const HingeJoint &in = addHinge(world, frame, a, {}, shaft), &out = addHinge(world, frame, b, world.body(b).position, shaft);
    addGear(world, a, b, shaft, 17, 31);
    Real mesh = 0;
    for (int i = 0; i < hertz; ++i) {
        applyTorque(world.body(a), torque * shaft);
        world.step(Real(1) / hertz);
        mesh = std::max(mesh, std::fabs(coordinate(world, in) + coordinate(world, out) / ratio));
    }
    const Real exact = torque / 2 / (1 / world.body(a).mass.inverseInertia.z + ratio * ratio / world.body(b).mass.inverseInertia.z);
    return {{"зацепление Z_A θ_A + Z_B θ_B, рад на зуб колеса A", mesh, kGap}, {"угол ведущего за 1 с, доля", std::fabs(coordinate(world, in) - exact) / exact, kMotion}};
}

// Рейка с шестернёй: момент τ на шестерне из покоя, θ = ½ τ t² / (I + m r²), ход рейки s = r θ.
Readings rack(bool fast) {
    World world = worldOf(fast, {});
    const Real radius = Real(0.02), torque = Real(1e-4);
    const Vector3 shaft{0, 1, 0}, travel{1, 0, 0};
    const BodyId base = world.addBody(Body{}), pinion = world.addBody(Body::cylinder(Real(0.008), radius, 1000));
    const BodyId bar = world.addBody(Body::box({Real(0.085), Real(0.008), Real(0.006)}, 1000, {0, 0, radius + Real(0.006)}));
    const HingeJoint& turn = addHinge(world, base, pinion, {}, shaft);
    const SliderJoint& slide = addSlider(world, base, bar, world.body(bar).position, travel);
    addRackAndPinion(world, bar, pinion, {}, shaft, travel, radius);
    Real mesh = 0;
    for (int i = 0; i < hertz; ++i) {
        applyTorque(world.body(pinion), torque * shaft);
        world.step(Real(1) / hertz);
        mesh = std::max(mesh, std::fabs(coordinate(world, slide) - radius * coordinate(world, turn)));
    }
    const Real exact = torque / 2 / (1 / world.body(pinion).mass.inverseInertia.y + massOf(world.body(bar)) * radius * radius);
    return {{"зацепление s − r θ, м", mesh, kGap}, {"угол шестерни за 1 с, доля", std::fabs(std::fabs(coordinate(world, turn)) - exact) / exact, kMotion}};
}

// Путь, прямая под 30°: тот же ход, что у ползуна, s = ½ g sin α t².
Readings pathLine(bool fast) {
    World world = worldOf(fast, {0, -kG, 0});
    const Vector3 axis{std::sqrt(Real(3)) / 2, Real(-0.5), 0};
    const BodyId base = world.addBody(Body{}), id = world.addBody(Body::box({Real(0.05), Real(0.05), Real(0.05)}, 1000));
    addPathJoint(world, base, id, {}, {Vector3{}, 2 * axis, 4 * axis});
    Real side = 0;
    for (int i = 0; i < hertz; ++i) {
        world.step(Real(1) / hertz);
        const Vector3 at = world.body(id).position;
        side = std::max(side, (at - at.dot(axis) * axis).length());
    }
    return {{"уход с прямой, м", side, kGap}, {"ход по прямой за 1 с, доля", std::fabs(world.body(id).position.dot(axis) - kG / 4) / (kG / 4), kMotion}};
}

// Путь, окружность радиуса R через 32 точки: бусина — математический маятник, θ'' = −(g / R) sin θ.
Readings pathCircle(bool fast) {
    World world = worldOf(fast, {0, -kG, 0});
    const Real radius = Real(0.5), release = 2 * kPi * 5 / 32; // бусина стоит в пятой точке кривой
    std::vector<Vector3> through;
    for (int k = 0; k < 32; ++k) through.push_back({radius * std::sin(2 * kPi * k / 32), -radius * std::cos(2 * kPi * k / 32), 0});
    const BodyId base = world.addBody(Body{}), id = world.addBody(Body::box({Real(0.05), Real(0.05), Real(0.05)}, 1000, through[5]));
    addPathJoint(world, base, id, through[5], through, true);
    const Real start = energyOf(world.body(id));
    Real gap = 0, drift = 0;
    for (int i = 0; i < 2 * hertz; ++i) {
        world.step(Real(1) / hertz);
        gap = std::max(gap, std::fabs(world.body(id).position.length() - radius)), drift = std::max(drift, std::fabs(energyOf(world.body(id)) - start));
    }
    const Body& b = world.body(id);
    return {{"уход с окружности, м", gap, kGap}, {"угол на окружности через 2 с против Рунге — Кутты, рад", std::fabs(std::atan2(b.position.x, -b.position.y) - pendulum(kG / radius, release, 2)), kMotion},
            {"энергия на окружности, доля m g R", drift / (kG * radius * massOf(b)), kKept}};
}
// Трос: пружина нулевой длины k с демпфером c тянет куб массы m к неподвижной точке — затухающий осциллятор,
// x(t) = x₀ e^{−γt} (cos ω t + γ/ω sin ω t), γ = c / 2m, ω = √(k/m − γ²).
Readings tether(bool fast) {
    World world = worldOf(fast, {});
    const Real away = Real(0.2), damping = Real(0.5);
    const BodyId base = world.addBody(Body{}), id = world.addBody(Body::box({Real(0.05), Real(0.05), Real(0.05)}, 1000, {away, 0, 0}));
    const Real mass = massOf(world.body(id)), stiffness = mass * 4 * kPi * kPi; // период без демпфера — 1 с
    addTether(world, base, {}, id, {away, 0, 0}, stiffness, damping);
    Real side = 0;
    for (int i = 0; i < hertz; ++i) {
        world.step(Real(1) / hertz);
        side = std::max(side, std::hypot(world.body(id).position.y, world.body(id).position.z));
    }
    const Real decay = damping / (2 * mass), rate = std::sqrt(stiffness / mass - decay * decay);
    const Real exact = away * std::exp(-decay) * (std::cos(rate) + decay / rate * std::sin(rate));
    return {{"уход с прямой, м", side, kGap}, {"положение через 1 с, доля размаха", std::fabs(world.body(id).position.x - exact) / away, kMotion}};
}

struct Kind { const char* name; Readings (*measure)(bool fast); };
constexpr Kind kKinds[] = {{"шарнир", hinge}, {"шаровое", ball}, {"сварка", weld}, {"ползун", slider}, {"цилиндрическое", cylindrical}, {"расстояние", distance},
                           {"кардан", cardan}, {"шестерни", gear}, {"рейка с шестернёй", rack}, {"путь по прямой", pathLine}, {"путь по окружности", pathCircle}, {"трос", tether}};
} // namespace

int main(int argc, char** argv) {
    if (const char* threads = std::getenv("KP_THREADS")) WorkerPool::shared().resize(std::atoi(threads));
    if (const char* rate = std::getenv("KP_HERTZ")) hertz = std::atoi(rate);
    for (const Kind& kind : kKinds)
        for (const bool fast : {false, true}) {
            if (argc > 1 && &kind != &kKinds[std::atoi(argv[1])]) continue;
            for (const Reading& r : kind.measure(fast))
                std::printf("{\"kind\":\"joint_check\",\"joint\":\"%s\",\"step\":\"%s\",\"hertz\":%d,\"metric\":\"%s\",\"value\":%.6g,\"tolerance\":%.6g}\n", kind.name, fast ? "быстрый" : "точный", hertz, r.metric,
                            double(r.value), double(r.tolerance)),
                    std::fflush(stdout);
        }
}
