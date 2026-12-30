#include "Viewer.hpp"

#include "world/AreaImpulse.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

using namespace kp;

void Viewer::load(size_t index) {
    contactOverlay.clear();
    look(index);
    scene = index;
    world = scenes()[index].build();
    showContacts = showNumbers = !isCrowded();
    world.sleeping = isCalm;
    grab = {};
    drive = {};
    frame = mostSegments = 0;
    lag = 0;
    lastStep = slowestStep = 0;
    worstError = worstGap = 0;
    judged = isEdited = false, verdict.clear();
}

// Вид выбирает пользователь: угол остаётся как был, приближение — той же долей расстояния, подходящего сцене.
// Та же сцена заново вида не меняет.
void Viewer::look(size_t index) {
    const bool first = world.bodies().empty();
    if (!first && index == scene) return;
    const double zoom = first ? 1 : camera.distance / scenes()[scene].distance;
    camera.target = scenes()[index].lookAt, camera.distance = zoom * scenes()[index].distance;
}

void Viewer::step() {
    world.maxSegments = kMostSegments;
    world.method = method;
    // Порог сна у шага с проходами — как у Box3D, 5 см/с: остаточная дрожь мягких контактов ниже
    // него. Точному шагу хватает десятой доли миллиметра в секунду.
    world.sleepSpeed = method == StepMethod::Exact ? Real(1e-4) : Real(0.05);
    // Время до сна — 2 с, как у Bullet: за полсекунды засыпал куб, поставленный на ребро с наклоном до
    // 0,1° от равновесия; за 2 с он успевает упасть уже с 0,001°.
    world.sleepTime = 2;
    const Real drag = Real(air());
    for (size_t i = 0; i < world.bodies().size(); ++i) {
        if (!world.contains(world.idAt(int(i)))) continue;
        Body& body = world.body(world.idAt(int(i)));
        body.linearDamping = drag;
        body.angularDamping = drag;
    }
    const Scene& current = scenes()[scene];
    world.settings.substeps = current.singleSubstep ? 1 : substeps;
    const int updates = current.updatesPerFrame;
    // Жёсткость как у Box3D: 7,5 Гц на подшаг кадра в 1/60 с (при 4 подшагах — его 30 и 60 Гц). Считается по
    // подшагам всего кадра: у сцен с одним подшагом на шаг мира иначе выходило 7,5 Гц, и столбики оседали.
    if (method == StepMethod::Realtime)
        world.settings.jointHertz = 2 * Real(7.5) * Real(world.settings.substeps * updates);
    const Real dt = kFrame / updates;
    lastStep = 0;
    for (int update = 0; update < updates; ++update) {
        if (current.control && !isEdited) current.control(world, frame * double(kFrame) + update * double(dt));
        if (current.vehicle) current.vehicle->apply(world, drive);
        const auto start = std::chrono::steady_clock::now();
        world.step(dt);
        lastStep += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        mostSegments = std::max(mostSegments, world.report().segments);
        lag += double(world.report().unfinished);
    }
    slowestStep = std::max(slowestStep, lastStep);
    if (current.vehicle && world.contains(current.vehicle->chassis()))
        camera.target = world.body(current.vehicle->chassis()).position;
    finishFrame();
}

void Viewer::finishFrame() {
    ++frame;
    worstGap = std::max(worstGap, double(world.joints().largestError(world.bodies())));
    if (isEdited) return;
    const double time = frame * double(kFrame);
    if (const StandardScene* standard = scenes()[scene].standard; standard && !judged && time >= standard->checkAt)
        verdict = standard->verdict(standard->build(), world), judged = true;
    if (const ExactScene* exact = scenes()[scene].exact)
        worstError = std::max(worstError, std::abs(exact->measured(world) - exact->exact(time - lag)));
}

void Viewer::explode(Vector3 direction) {
    constexpr Real kRadius = Real(1.5);    // м
    constexpr Real kImpulsePerArea = 1000; // Н·с/м²: куб со стороной 1 м рядом с взрывом получит 1000 Н·с
    const CastHit hit = castRay(world, {camera.eye(), direction});
    if (hit) applyExplosionForce(world, hit.point, kRadius, kImpulsePerArea);
}

void Viewer::eraseAt(Vector3 direction) {
    int place = grab.body;
    if (place < 0) place = castRay(world, {camera.eye(), direction}).body;
    if (place < 0) return;
    release();
    // Вместе с телом уходит и привязь мыши, если она держалась за него.
    if (grab.tether && (grab.tether->a == place || grab.tether->b == place)) grab.tether = nullptr;
    world.removeBody(world.idAt(place));
    isEdited = true;
}

// Стенки ящика и чаша прозрачны, и предмет за ними виден. Поэтому мышь берёт первое подвижное тело на луче, а
// неподвижные пропускает: в этой копии мира у них нет формы.
bool Viewer::grabAt(Vector3 direction) {
    std::vector<Body> movable = world.bodies();
    for (size_t i = 0; i < movable.size(); ++i)
        if (movable[i].hasInfiniteMass() && !world.asleep(world.idAt(int(i)))) movable[i].shape = nullptr;
    const CastHit hit = castRay(movable, {camera.eye(), direction});
    if (!hit) return false;
    const BodyId held = world.idAt(hit.body);
    world.wake(held); // спящее тело на время сна неподвижно: сначала разбудить
    if (world.bodies()[size_t(hit.body)].hasInfiniteMass()) return false;
    // Второй конец привязи держит неподвижное тело сцены; если такого нет — тело без формы.
    const auto canBeHand = [&](int place) {
        const Body& body = world.bodies()[size_t(place)];
        const BodyId id = world.idAt(place);
        return world.contains(id) && body.hasInfiniteMass() && !world.asleep(id) && !isDriven(body);
    };
    int place = 0;
    while (place < int(world.bodies().size()) && !canBeHand(place)) ++place;
    const BodyId hand = place < int(world.bodies().size()) ? world.idAt(place) : world.addBody(Body{});
    const double mass = 1 / double(world.body(held).mass.inverseMass);
    const double omega = 2 * 3.14159265358979323846 * kGrabFrequency;
    const TetherJoint tether(int(hand), world.body(hand), hit.body, world.body(held), hit.point, hit.point,
                             Real(mass * omega * omega), Real(2 * mass * omega));
    if (grab.tether) *grab.tether = tether;
    else grab.tether = &addTether(world, hand, hit.point, held, hit.point, tether.stiffness, tether.damping);
    grab.body = hit.body;
    grab.depth = double(camera.axes().forward.dot(hit.point - camera.eye()));
    return true;
}

void Viewer::dragTo(Vector3 direction) {
    if (grab.body < 0) return;
    TetherJoint& tether = *grab.tether;
    const Vector3 target = camera.eye() + Real(grab.depth / double(direction.dot(camera.axes().forward))) * direction;
    tether.anchorA = world.bodies()[size_t(tether.a)].pose().localPoint(target);
}

void Viewer::release() {
    if (grab.body < 0) return;
    grab.tether->stiffness = grab.tether->damping = 0;
    grab.body = -1;
}

DebugGeometry Viewer::geometry() {
    DebugGeometry all = debugBodyGeometry(world, false, !isCrowded());
    if (showContacts) {
        const DebugGeometry& markers = contactOverlay.sample(world);
        all.lines.insert(all.lines.end(), markers.lines.begin(), markers.lines.end());
        all.points.insert(all.points.end(), markers.points.begin(), markers.points.end());
    }
    if (grab.body >= 0) {
        const TetherJoint& tether = *grab.tether;
        const Vector3 from = world.bodies()[size_t(tether.b)].pose().point(tether.anchorB);
        const Vector3 to = world.bodies()[size_t(tether.a)].pose().point(tether.anchorA);
        all.lines.push_back({from, to, DebugKind::ClosestPoints});
        all.points.push_back({from, DebugKind::ClosestPoints});
        all.points.push_back({to, DebugKind::ClosestPoints});
    }
    return all;
}
