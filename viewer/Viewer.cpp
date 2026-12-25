#include "Viewer.h"

#include "CubeScenes.h"

#include <algorithm>
#include <chrono>
#include <cmath>

using namespace kp;

void Viewer::load(size_t index) {
    contactOverlay.clear();
    look(index);
    if (scene != index) isAirSet = false;
    scene = index;
    world = scenes()[index].build();
    clearView(world.bodies().size() > kCrowd);
    world.sleeping = sleeping;
    world.shockPropagation = shockPropagation;
    grab = {};
    drive = {};
    placing = -1;
    frame = mostSegments = 0;
    lag = 0;
    lastStep = slowestStep = 0;
    worstError = worstGap = 0;
    judged = false, verdict.clear();
    mass.reset(), massError.clear();
    if (massMode != Mass::Off) loadMass();
}

// Вид выбирает пользователь: угол остаётся как был, приближение — той же долей расстояния, подходящего сцене: сцены разного размера. Та же
// сцена заново вида не меняет.
void Viewer::look(size_t index) {
    const bool first = world.bodies().empty();
    if (!first && index == scene) return;
    const double zoom = first ? 1 : camera.distance / scenes()[scene].distance;
    camera.target = scenes()[index].lookAt, camera.distance = zoom * scenes()[index].distance;
}

void Viewer::clearView(bool crowd) {
    if (crowd == crowded) return;
    crowded = crowd;
    for (DebugKind kind : {DebugKind::Shape, DebugKind::ContactPoint, DebugKind::ContactNormal}) show[int(kind)] = !crowd;
    showBodyNumbers = !crowd;
}

// Мир сцены — в массовый режим: подшаги окна, частота и затухание касания, воздух и сон — как у окна.
void Viewer::loadMass() {
    try {
        // Мир, каким его видит первый шаг: управление уже задало скорости движимым телам (они станут ведомыми), силы — нет.
        World start = world;
        if (scenes()[scene].control) scenes()[scene].control(start, 0);
        for (size_t i = 0; i < start.bodies().size(); ++i) start.body(BodyId(int(i))).force = start.body(BodyId(int(i))).torque = {};
        gpu::scenes::Scene built = gpu::scenes::sceneOf(start);
        massLed = built.led;
        gpu::CubeSystem::Settings& s = built.settings;
        const StepSettings standard;
        s.substeps = scenes()[scene].controlled() && scenes()[scene].singleSubstep ? 1 : substeps, s.contactHertz = s.staticHertz = gpu::scenes::kContactHertz, s.dampingRatio = gpu::scenes::kContactDamping;
        s.jointHertz = float(standard.jointHertz), s.jointDampingRatio = float(standard.jointDamping); // как у шагов процессора, а не 60 Гц Box3D
        s.damping = air();
        s.sleepSpeed = sleeping ? 0.05f : 0;
        s.onProcessor = massMode == Mass::Processor;
        mass = gpu::scenes::systemOf(built);
    } catch (const std::exception& e) {
        massError = e.what();
    }
}

// Управление сцены и машина правят мир-зеркало (силы, приводы, скорости ведомых тел), отсюда это уходит в массовый режим, как у
// редактора (KpFacade::massStep).
void Viewer::controlMass(double time) {
    const Scene& current = scenes()[scene];
    if (current.control) current.control(world, time);
    if (current.vehicle) current.vehicle->apply(world, drive);
    for (size_t i = 0; i < world.bodies().size(); ++i) {
        Body& body = world.body(BodyId(int(i)));
        if (isForced(body)) mass->bodies().applyForce(int(i), {body.force, body.torque}), body.force = body.torque = {};
    }
    for (const int i : massLed) mass->bodies().setVelocity(i, world.bodies()[size_t(i)].drivenVelocity, world.bodies()[size_t(i)].drivenSpin);
    for (size_t j = 0; j < world.joints().size(); ++j)
        if (const SingleFreedomJoint* motor = world.joints()[j].singleFreedom()) // и выключенный мотор: управление могло его снять
            mass->setDrive(int(j), motor->holdSpeed, float(motor->driveSpeed), float(motor->driveStrength));
}

int Viewer::frameUpdates() const {
    return updatesPerFrame > 0 ? updatesPerFrame : scenes()[scene].updatesPerFrame;
}

// Кадр массового режима: тяга мыши импульсом (mouseImpulse) к концу привязи у курсора, затем шаги мира. Сцене с управлением —
// столько шагов за кадр, сколько у шага процессора, и управление перед каждым: сила, посчитанная раз за кадр, отстаёт от
// движения и раскачивает тело.
void Viewer::stepMass() {
    if (!mass) return;
    const auto start = std::chrono::steady_clock::now();
    if (grab.body >= 0 && size_t(grab.body) < mass->bodies().states().size()) {
        const TetherJoint& tether = *grab.tether;
        const Body& held = world.bodies()[size_t(grab.body)];
        const Vector3 point = held.pose().point(tether.anchorB), target = world.bodies()[size_t(tether.a)].pose().point(tether.anchorA);
        const Vector3 local = held.orientation.rotateInverse(point - held.position);
        mass->bodies().applyImpulse(grab.body, gpu::scenes::mouseImpulse(*mass, grab.body, held, local, target, kFrame));
    }
    const int count = scenes()[scene].controlled() ? frameUpdates() : 1;
    for (int update = 0; update < count; ++update) {
        controlMass(frame * double(kFrame) + update * double(kFrame) / count);
        mass->step(float(kFrame / count)), mass->finish();
        const std::vector<gpu::CubeSystem::State>& states = mass->bodies().states(); // после шага: states() читает карту заново
        for (size_t i = 0; i < states.size() && i < world.bodies().size(); ++i) gpu::scenes::copyMotion(states[i], world.body(BodyId(int(i))));
    }
    lastStep = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    slowestStep = std::max(slowestStep, lastStep);
    finishFrame();
}

void Viewer::step() {
    if (massMode != Mass::Off) return stepMass();
    world.shockPropagation = shockPropagation;
    world.maxSegments = segmentLimit;
    world.method = method;
    world.settings.rollingResistance = Real(rollingResistance) / 1000;
    // Порог сна у шага с проходами — как у Box3D, 5 см/с: остаточная дрожь мягких контактов ниже
    // него. Точному шагу хватает десятой доли миллиметра в секунду.
    world.sleepSpeed = method == StepMethod::Exact ? Real(1e-4) : Real(0.05);
    // Время до сна — 2 с, как у Bullet: за полсекунды засыпал куб, поставленный на ребро с наклоном до
    // 0,1° от равновесия; за 2 с он успевает упасть уже с 0,001°.
    world.sleepTime = 2;
    const Real drag = Real(air());
    for (size_t i = 0; i < world.bodies().size(); ++i) world.body(BodyId(int(i))).linearDamping = world.body(BodyId(int(i))).angularDamping = drag;
    // Каждому звену один раз, сколько бы сочленений его ни держало.
    for (const Joint& joint : world.joints())
        for (const int body : {joint.a, joint.b}) world.body(BodyId(body)).angularDamping = drag + Real(linkDrag);
    const Scene& current = scenes()[scene];
    world.settings.substeps = current.singleSubstep ? 1 : substeps;
    if (method == StepMethod::Realtime) world.settings.substeps *= substepScale;
    world.settings.relaxIterations = relaxIterations, world.settings.impactSweeps = impactSweeps;
    const int updates = frameUpdates();
    // Жёсткость как у Box3D: 7,5 Гц на подшаг кадра в 1/60 с (при 4 подшагах — его 30 и 60 Гц). Считается по
    // подшагам всего кадра: у сцен с одним подшагом на шаг мира иначе выходило 7,5 Гц, и столбики оседали.
    if (method == StepMethod::Realtime) {
        world.settings.jointHertz = 2 * Real(7.5) * Real(world.settings.substeps * updates);
    }
    const Real dt = kFrame / updates;
    lastStep = 0;
    for (int update = 0; update < updates; ++update) {
        if (current.control) current.control(world, frame * double(kFrame) + update * double(dt));
        if (current.vehicle) current.vehicle->apply(world, drive);
        for (const ImpulseTool& tool : impulses)
            if (tool.everyFrame) tool.fire(world, dt); // Н × с = Н·с
        const auto start = std::chrono::steady_clock::now();
        world.step(dt);
        lastStep += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        mostSegments = std::max(mostSegments, world.report().segments);
        lag += double(world.report().unfinished);
    }
    slowestStep = std::max(slowestStep, lastStep);
    if (current.vehicle) camera.target = world.body(current.vehicle->chassis()).position;
    finishFrame();
}

void Viewer::finishFrame() {
    ++frame;
    worstGap = std::max(worstGap, double(world.joints().largestError(world.bodies())));
    if (const StandardScene* standard = scenes()[scene].standard; standard && !judged && frame * double(kFrame) >= standard->checkAt)
        verdict = standard->verdict(standard->build(), world), judged = true;
    if (const ExactScene* exact = scenes()[scene].exact)
        worstError = std::max(worstError, std::abs(exact->measured(world) - exact->exact((frame * double(kFrame)) - lag)));
}

bool Viewer::asMeasured() const {
    const StepSettings standard;
    return damping == 0 && linkDrag == 0 && !sleeping && rollingResistance == 0 && shockPropagation == World::kDefaultShockPropagation && substeps == standard.substeps;
}

void Viewer::measure() {
    const StepSettings standard;
    damping = linkDrag = rollingResistance = 0, sleeping = false;
    shockPropagation = World::kDefaultShockPropagation;
    substeps = standard.substeps;
    load(scene);
}

bool Viewer::placeAt(Vector3 direction) {
    if (placing < 0) return false;
    if (const RayHit hit = castRay(world, {camera.eye(), direction})) impulses[size_t(placing)].center = hit.point;
    placing = -1;
    return true;
}

void Viewer::fireAll() {
    for (ImpulseTool& tool : impulses)
        if (!tool.everyFrame) tool.touched = tool.fire(world);
}

bool Viewer::grabAt(Vector3 direction) {
    const RayHit hit = castRay(world, {camera.eye(), direction});
    if (!hit) return false;
    world.wake(BodyId(hit.body)); // спящее тело на время сна неподвижно: сначала разбудить
    if (world.bodies()[size_t(hit.body)].isStatic()) return false;
    // Второй конец привязи держит неподвижное тело сцены; если такого нет — тело без формы.
    int hand = 0;
    while (hand < int(world.bodies().size()) && (!world.bodies()[size_t(hand)].isStatic() || world.asleep(BodyId(hand)) || isDriven(world.bodies()[size_t(hand)]))) ++hand;
    if (hand == int(world.bodies().size())) world.addBody(Body{});
    const BodyId held = BodyId(hit.body);
    const double mass = 1 / double(world.body(held).mass.inverseMass), omega = 2 * 3.14159265358979323846 * kGrabFrequency;
    const TetherJoint tether(hand, world.body(BodyId(hand)), hit.body, world.body(held), hit.point, hit.point, Real(mass * omega * omega), Real(2 * mass * omega));
    if (grab.tether) *grab.tether = tether;
    else grab.tether = &addTether(world, BodyId(hand), hit.point, held, hit.point, tether.stiffness, tether.damping);
    grab.body = hit.body;
    grab.depth = double(camera.axes().forward.dot(hit.point - camera.eye()));
    return true;
}

void Viewer::dragTo(Vector3 direction) {
    if (grab.body < 0) return;
    TetherJoint& tether = *grab.tether;
    const Vector3 target = camera.eye() + Real(grab.depth / double(direction.dot(camera.axes().forward))) * direction;
    tether.anchorA = world.body(BodyId(tether.a)).pose().localPoint(target);
}

void Viewer::release() {
    if (grab.body < 0) return;
    grab.tether->stiffness = grab.tether->damping = 0;
    grab.body = -1;
}

DebugGeometry Viewer::geometry() {
    DebugGeometry all = debugBodyGeometry(world, show[int(DebugKind::TreeNode)], show[int(DebugKind::Shape)]);
    if (!show[int(DebugKind::ContactPoint)] && !show[int(DebugKind::ContactNormal)]) return all; // отметки ищут касания заново
    const auto& markers = contactOverlay.sample(world, rawContactMarkers);
    all.lines.insert(all.lines.end(), markers.lines.begin(), markers.lines.end());
    all.points.insert(all.points.end(), markers.points.begin(), markers.points.end());
    return all;
}

DebugGeometry Viewer::visible(const DebugGeometry& all) const {
    DebugGeometry shown;
    for (const DebugLine& line : all.lines)
        if (show[int(line.kind)]) shown.lines.push_back(line);
    for (const DebugPoint& point : all.points)
        if (show[int(point.kind)]) shown.points.push_back(point);
    for (const ImpulseTool& tool : impulses) tool.draw(shown);
    if (grab.body >= 0) {
        const TetherJoint& tether = *grab.tether;
        const Vector3 from = world.bodies()[size_t(tether.b)].pose().point(tether.anchorB), to = world.bodies()[size_t(tether.a)].pose().point(tether.anchorA);
        shown.lines.push_back({from, to, DebugKind::ClosestPoints});
        shown.points.push_back({from, DebugKind::ClosestPoints}), shown.points.push_back({to, DebugKind::ClosestPoints});
    }
    return shown;
}
