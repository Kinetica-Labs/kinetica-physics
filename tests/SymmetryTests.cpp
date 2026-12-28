// Симметрии физики. Природа не отличает левое от правого и прошлое от будущего; движок обязан тоже.
//
// Зеркала. Тяжесть смотрит вниз, поэтому мир под ней не меняют четыре действия: ничего, зеркало x ↦ −x, зеркало
// z ↦ −z и их произведение — пол-оборота вокруг вертикали. Вместе это группа Клейна V₄ = Z₂ × Z₂: каждое действие само
// себе обратно, порядок не важен. Действие только меняет знаки координат, а смена знака в IEEE 754 точна, поэтому любое
// расхождение в проверке — асимметрия движка, а не округление самого действия.
//
// Действие g = diag(sx, 1, sz) на тело:
//   место и импульс       v ↦ g v                   вектор;
//   момент импульса       L ↦ det(g) g L            псевдовектор: зеркало меняет направление вращения;
//   поворот (w, u)        ↦ (w, det(g) g u)         поза R ↦ g R g⁻¹: форма симметрична в своих осях x и z, поэтому
//                                                   g R x = (g R g⁻¹)(g x) — то же тело (брусок, шар, капсула вдоль y).
//
// Три закона:
//   представление         ρ(a) ρ(b) = ρ(ab) — действие и правда действие группы;
//   эквивариантность      шаг(ρ(g) мир) = ρ(g) шаг(мир) — для каждого g и любого мира;
//   инвариантность        если ρ(g) мир — тот же мир с переставленными телами π, то и после шагов ρ(g) мир = π мир.
// Нётер. Непрерывной симметрии отвечает закон сохранения: сдвиг мира — импульс, поворот — момент импульса. Без тяжести
// и опор внешних сил нет, и сумма импульсов Σ p и моментов Σ (x × p + L) обязана пережить любую кучу столкновений.
// Время. Обращение t ↦ −t меняет знак импульсов: прокрутить вперёд, обратить, прокрутить столько же — тело обязано
// вернуться туда, откуда начало. Это группа Z₂, и её закон держит только обратимая схема шага.
#include "Check.hpp"
#include "TestWorld.hpp"

#include "scenes/StandardScenes.hpp"

#include <cmath>
#include <cstring>
#include <optional>
#include <vector>

namespace {
using namespace kp;
using namespace kp::test;

// Элемент группы Клейна: знаки осей x и z.
struct AxisMirror {
    Real x = 1, z = 1;

    Real det() const { return x * z; }
    Vector3 vector(Vector3 v) const { return {x * v.x, v.y, z * v.z}; }
    Vector3 axial(Vector3 v) const { return det() * vector(v); }
    Quaternion turn(Quaternion q) const {
        const Vector3 axis = axial({q.x, q.y, q.z});
        return {q.w, axis.x, axis.y, axis.z};
    }
    Body body(Body body) const {
        body.position = vector(body.position);
        body.linearMomentum = vector(body.linearMomentum);
        body.angularMomentum = axial(body.angularMomentum);
        body.orientation = turn(body.orientation);
        return body;
    }
    World world(World world) const {
        for (size_t i = 0; i < world.bodies().size(); ++i) world.body(BodyId(i)) = body(world.bodies()[i]);
        return world;
    }
};
AxisMirror operator*(AxisMirror a, AxisMirror b) { return {a.x * b.x, a.z * b.z}; }

const AxisMirror kKlein[] = {{1, 1}, {-1, 1}, {1, -1}, {-1, -1}};
const char* mirrorName(AxisMirror g) {
    if (g.x > 0) return g.z > 0 ? "тождество" : "зеркало z";
    return g.z > 0 ? "зеркало x" : "пол-оборота";
}

double turnGap(Quaternion a, Quaternion b) {
    return std::fmax(std::fmax(std::fabs(double(a.w - b.w)), std::fabs(double(a.x - b.x))),
                     std::fmax(std::fabs(double(a.y - b.y)), std::fabs(double(a.z - b.z))));
}

// Наибольшее расхождение тел мира a с телами мира b, переставленными по order (order[i] — тело b на месте i).
struct Gap {
    double place = 0, turn = 0; // м, доли единичного кватерниона
};
Gap gapOf(const World& a, const World& b, const std::vector<size_t>& order) {
    Gap gap;
    for (size_t i = 0; i < order.size(); ++i) {
        const Body &left = a.bodies()[i], &right = b.bodies()[order[i]];
        gap.place = std::fmax(gap.place, double((left.position - right.position).length()));
        gap.turn = std::fmax(gap.turn, turnGap(left.orientation, right.orientation));
    }
    return gap;
}
std::vector<size_t> sameOrder(const World& world) {
    std::vector<size_t> order(world.bodies().size());
    for (size_t i = 0; i < order.size(); ++i) order[i] = i;
    return order;
}

// Представление: ρ(a) ρ(b) = ρ(ab) до бита на всех 16 парах — знаки псевдовектора и поворота согласованы.
void representationLaw() {
    Body body = Body::box({0.1, 0.2, 0.3}, 1000, {0.3, 1.1, -0.7});
    body.orientation = Quaternion::fromRotationVector({Real(0.4), Real(-0.9), Real(0.2)});
    body.linearMomentum = {1, -2, 3};
    body.angularMomentum = {-0.5, 0.25, 2};
    for (AxisMirror a : kKlein)
        for (AxisMirror b : kKlein) {
            const Body twice = a.body(b.body(body)), once = (a * b).body(body);
            CHECK(twice.position == once.position && twice.orientation == once.orientation &&
                      twice.angularMomentum == once.angularMomentum && twice.linearMomentum == once.linearMomentum,
                  "представление: %s · %s не равно их произведению", mirrorName(a), mirrorName(b));
        }
}

// Мир без всякой симметрии: стопка со сдвигами и поворотами, шар с подкруткой, наклонная капсула.
World lopsided(StepMethod method) {
    World world = worldOf(method);
    world.addBody(slab());
    for (int k = 0; k < 3; ++k) {
        Body brick = Body::box({0.3, 0.1, 0.2}, 1000, {Real(0.04) * k, Real(0.1 + 0.2 * k), Real(-0.03) * k});
        brick.orientation = Quaternion::fromRotationVector({0, Real(0.15) * k, 0});
        world.addBody(brick);
    }
    Body ball = Body::sphere(0.2, 1000, {1.5, 0.2, 0.5});
    ball.linearMomentum = {Real(-2) / ball.mass.inverseMass, 0, Real(0.5) / ball.mass.inverseMass};
    ball.angularMomentum = {Real(0.3), Real(0.2), Real(-0.4)};
    world.addBody(ball);
    Body capsule = Body::capsule(0.3, 0.1, 1000, {-1, 0.8, 0.4});
    capsule.orientation = Quaternion::fromRotationVector({Real(0.5), 0, Real(0.3)});
    world.addBody(capsule);
    return world;
}

// Эквивариантность: две секунды отражённого мира против отражения двух секунд исходного.
void equivariance(StepMethod method) {
    for (AxisMirror g : kKlein) {
        World plain = lopsided(method), mirrored = g.world(lopsided(method));
        run(plain, 120);
        run(mirrored, 120);
        const Gap gap = gapOf(g.world(plain), mirrored, sameOrder(plain));
        CHECK(gap.place <= 1e-9 && gap.turn <= 1e-9, "эквивариантность, %s, %s: место %.3g м, поворот %.3g",
              nameOf(method), mirrorName(g), gap.place, gap.turn);
    }
}

// Перестановка тел, которую задаёт собственная симметрия мира: тело i переходит в тело π(i); если хоть одному пары
// нет — мир не симметричен. Сцены строятся десятичными долями, и пара совпадает лишь до последних битов: кирпич стены
// стоит на 0,4 k − 1 м, и 0,4 · 1 − 1 не равно −(0,4 · 4 − 1) в последнем бите.
constexpr Real kLastBits = 1e-12; // м и доли кватерниона: несколько последних битов у чисел порядка метра
std::optional<std::vector<size_t>> symmetryOf(const World& world, AxisMirror g) {
    const World image = g.world(world);
    std::vector<size_t> order(world.bodies().size());
    for (size_t i = 0; i < order.size(); ++i) {
        size_t match = order.size();
        for (size_t j = 0; j < order.size(); ++j)
            if ((image.bodies()[i].position - world.bodies()[j].position).length() <= kLastBits &&
                turnGap(image.bodies()[i].orientation, world.bodies()[j].orientation) <= kLastBits)
                match = j;
        if (match == order.size()) return std::nullopt;
        order[i] = match;
    }
    return order;
}

// Инвариантность: стена из стандартного набора зеркальна по z = 0, шар летит по самой плоскости. До удара пары кирпичей
// обязаны совпасть с отражением до округления, через 1 с после удара — до миллиметра. Точный шаг проверяется только до
// удара: развал стены стоит ему минуты счёта на каждую десятую долю секунды, и число после удара берётся из замера.
void wallInvariance(StepMethod method) {
    World world;
    for (const StandardScene& scene : standardScenes())
        if (!std::strcmp(scene.key, "wall")) world = scene.build();
    world.method = method;
    const AxisMirror mirror{1, -1};
    const std::optional<std::vector<size_t>> order = symmetryOf(world, mirror);
    CHECK(order.has_value(), "стена не зеркальна по z = 0");
    if (!order) return;
    run(world, 18); // 0,3 с: шар ещё не долетел
    const Gap before = gapOf(mirror.world(world), world, *order);
    CHECK(before.place <= 1e-12 && before.turn <= 1e-12, "зеркало стены до удара, %s: место %.3g м, поворот %.3g",
          nameOf(method), before.place, before.turn);
    if (isExact(method)) return;
    run(world, 60);
    const Gap after = gapOf(mirror.world(world), world, *order);
    CHECK(after.place <= 1e-3, "зеркало стены после удара, %s: пары разошлись на %.3g м", nameOf(method), after.place);
}

// Обращение времени: книга кувыркается без тяжести 10 с вперёд, импульсы меняют знак, ещё 10 с — она там же.
void timeReversal(StepMethod method) {
    World world = weightless(method);
    Body book = Body::box({0.1, 0.02, 0.15}, 1000, {0.5, 1, -0.25});
    book.linearMomentum = {Real(0.2) / book.mass.inverseMass, 0, 0};
    book.angularMomentum = {Real(0.01), Real(0.2), Real(0.003)};
    const BodyId id = world.addBody(book);
    run(world, 600);
    Body& turned = world.body(id);
    turned.linearMomentum = -turned.linearMomentum;
    turned.angularMomentum = -turned.angularMomentum;
    run(world, 600);
    const double place = double((world.body(id).position - book.position).length());
    const double turn = turnGap(world.body(id).orientation, book.orientation);
    CHECK(place <= 1e-9 && turn <= 1e-9, "обращение времени, %s: место %.3g м, поворот %.3g", nameOf(method), place,
          turn);
}

// Шесть тел летят навстречу с подкруткой и сталкиваются в кучу; опор нет, тяжести нет.
World collidingCloud(StepMethod method) {
    World world = weightless(method);
    const Body shapes[] = {Body::box({0.2, 0.1, 0.15}, 1000), Body::sphere(0.15, 2000),
                           Body::capsule(0.2, 0.1, 800),      Body::box({0.1, 0.1, 0.1}, 3000),
                           Body::sphere(0.25, 500),           Body::box({0.3, 0.05, 0.1}, 1500)};
    for (int k = 0; k < 6; ++k) {
        const SinCos around = evenTurn(k, 6);
        Body body = shapes[k];
        body.position = {2 * around.cos, Real(0.05) * k, 2 * around.sin};
        body.orientation = Quaternion::fromRotationVector({Real(0.3) * k, Real(0.2), Real(-0.1) * k});
        const Vector3 velocity{-2 * around.cos + Real(0.1) * k, Real(0.05), -2 * around.sin};
        body.linearMomentum = (1 / body.mass.inverseMass) * velocity;
        body.angularMomentum = body.orientation.rotate({Real(0.02) * k, Real(0.03), Real(-0.01)});
        world.addBody(body);
    }
    return world;
}

struct Totals {
    Vector3 momentum, angularMomentum; // Н·с, Н·м·с вокруг начала координат
    double momentumScale = 0, angularScale = 0; // суммы модулей: от них считается допуск
};
Totals totalsOf(const World& world) {
    Totals totals;
    for (const Body& body : world.bodies()) {
        const Vector3 orbital = body.position.cross(body.linearMomentum);
        totals.momentum += body.linearMomentum;
        totals.angularMomentum += orbital + body.angularMomentum;
        totals.momentumScale += double(body.linearMomentum.length());
        totals.angularScale += double(orbital.length() + body.angularMomentum.length());
    }
    return totals;
}

// Три секунды: тела сходятся к первой и сталкиваются, куча разлетается.
void noether(StepMethod method) {
    World world = collidingCloud(method);
    const Totals start = totalsOf(world);
    run(world, 180);
    const Totals end = totalsOf(world);
    const double momentum = double((end.momentum - start.momentum).length()) / start.momentumScale;
    const double angular = double((end.angularMomentum - start.angularMomentum).length()) / start.angularScale;
    CHECK(momentum <= 1e-12, "Нётер, импульс, %s: ушло %.3g от масштаба", nameOf(method), momentum);
    CHECK(angular <= 1e-9, "Нётер, момент импульса, %s: ушло %.3g от масштаба", nameOf(method), angular);
}

} // namespace

void symmetryTests() {
    representationLaw();
    for (StepMethod method : kStepMethods) {
        equivariance(method);
        wallInvariance(method);
        timeReversal(method);
        noether(method);
    }
}
