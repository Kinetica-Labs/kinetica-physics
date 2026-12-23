// Массовый режим: сцена на карте, создание и кадр. Кадр (step) идёт шагами, по файлу на шаг — как ядра (kernels/CubeKernels.cu):
//   1. CubeSystemBroadPhase.cpp — пары кусков: сетка и соседи;
//   2. CubeSystemManifolds.cpp  — площадки пар и записи пар решателя;
//   3. CubeSystemColors.cpp     — раскраска: у пар одного цвета нет общих подвижных тел;
//   4. CubeSystemIslands.cpp    — острова: малый решается целиком одним блоком;
//   5. CubeSystemSolver.cpp     — подшаги мягкого шага Box3D и отскок.
// Массивы на карте по этим шагам — CubeSystemMemory.h, отчёт — CubeSystemReport.cpp.

#include "CubeSystemMemory.h"

#include "CubeBodies.h"
#include "CubeJoints.h"
#include "CubeSleep.h"
#include "CubeWide.h"
#include "ShapeTable.h"

#include <collision/ContactPair.h>
#include <collision/shapes/ConvexHull.h>
#include <math/math_functions.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <stdexcept>

extern const char kKernelsFloatPtx[];

namespace kp::gpu {

// Цилиндр — призма из kCylinderSides сторон с вершинами на окружности полного радиуса (ядро плюс скругление), как b3CreateCylinder у
// Box3D: массовый режим берёт многогранники. Масса и инерция тела — от настоящего цилиндра. 2 · 16 вершин — наибольшая оболочка
// ядра (kLargeHullVertices); ступенька при качении — R (1 − cos π/16), 1,9 мм при R = 10 см.
constexpr int kCylinderSides = 16;

std::shared_ptr<const ConvexShape> cylinderPrism(const ShapeData& cylinder) {
    const Real radius = cylinder.coreRadius + cylinder.radius, half = cylinder.halfLength + cylinder.radius;
    std::vector<Vector3> points;
    for (int k = 0; k < kCylinderSides; ++k) {
        const SinCos turn = sinCos(2 * kPi * Real(k) / Real(kCylinderSides));
        points.push_back({radius * turn.cos, -half, radius * turn.sin}), points.push_back({radius * turn.cos, half, radius * turn.sin});
    }
    return std::make_shared<ConvexHull>(ConvexHull::fromPoints(points));
}

// Сцена на CPU простыми массивами во float в порядке тел на карте: ряд подвижных — тела с массой, за ними ведомые, — затем
// неподвижные; куски — в том же порядке тел.
// Поза куска в мире (piecePosition) — только для границ сетки: на карте её ставит cubePlacePieces.
struct HostScene {
    std::vector<float> position, orientation, state, inverseMass, inverseInertia;                     // тела
    std::vector<float> placement, placementTurn, piecePosition, halfExtent, friction, restitution;     // куски
    std::vector<int> bodyOf, firstPiece, order; // тело куска; первый кусок тела; место тела сцены среди тел на карте
    std::vector<CollisionFilter> filter; // фильтр столкновений тела
    std::vector<Body> parts;        // куски как тела — для таблицы форм
    std::map<const ConvexShape*, std::shared_ptr<const ConvexShape>> prisms; // цилиндр → его призма: копии тела делят форму
    ShapeTable table;
    int dynamic = 0, dynamicPieces = 0, massive = 0; // подвижных тел и их кусков; тел с массой

    template <class Motion> void add(const Body& body, const Motion& motion, bool moves) {
        const int at = int(inverseMass.size());
        for (Real v : {body.position.x, body.position.y, body.position.z}) position.push_back(float(v));
        for (Real v : {body.orientation.w, body.orientation.x, body.orientation.y, body.orientation.z}) orientation.push_back(float(v));
        std::vector<float> record(kStateFloats, 0.0f); // SolverState: скорость, вращение — остальное заполнит начало кадра
        std::copy_n(motion.velocity, 3, record.begin()), std::copy_n(motion.spin, 3, record.begin() + 3);
        state.insert(state.end(), record.begin(), record.end());
        inverseMass.push_back(float(body.mass.inverseMass)), filter.push_back(body.filter);
        for (Real v : {body.mass.inverseInertia.x, body.mass.inverseInertia.y, body.mass.inverseInertia.z}) inverseInertia.push_back(float(v));
        firstPiece.push_back(int(bodyOf.size()));
        // Стоящее тело без формы — опора сочленений: кусков нет, касаний нет.
        if (!moves && body.isStatic() && body.partCount() == 1 && !body.part(0).shape) return;
        for (int k = 0; k < body.partCount(); ++k) addPiece(body.part(k), at);
        dynamic += moves, dynamicPieces += moves ? body.partCount() : 0, massive += !body.isStatic();
    }

private:
    // Кусок: поза в осях тела, охват — брусок в осях куска, вмещающий форму (у бруска — он сам).
    void addPiece(Body part, int body) {
        if (part.shape && part.shape->data().kind == ShapeKind::Cylinder) {
            std::shared_ptr<const ConvexShape>& prism = prisms[part.shape.get()];
            if (!prism) prism = cylinderPrism(part.shape->data());
            part.shape = prism;
        }
        const ConvexHull* hull = part.shape ? part.shape->hull() : nullptr;
        const ShapeData data = part.shape ? part.shape->data() : ShapeData{};
        const bool round = part.shape && (data.kind == ShapeKind::Point || data.kind == ShapeKind::Segment);
        if (!hull && !round) throw std::runtime_error("CubeSystem: форма тела — не выпуклая оболочка, не шар, не капсула и не цилиндр");
        if (hull && (viewOf(*hull).vertexCount > kLargeHullVertices || viewOf(*hull).faceCount > kLargeHullFaces))
            throw std::runtime_error("CubeSystem: оболочка из " + std::to_string(viewOf(*hull).vertexCount) + " вершин и " + std::to_string(viewOf(*hull).faceCount) +
                                     " граней — ядро берёт до " + std::to_string(kLargeHullVertices) + " и " + std::to_string(kLargeHullFaces));
        const Transform local = part.placed ? part.placement : Transform{}, world = part.pose();
        for (Real v : {local.position.x, local.position.y, local.position.z}) placement.push_back(float(v));
        for (Real v : {world.position.x, world.position.y, world.position.z}) piecePosition.push_back(float(v));
        for (Real v : {local.orientation.w, local.orientation.x, local.orientation.y, local.orientation.z}) placementTurn.push_back(float(v));
        Vector3 reach = round ? Vector3{data.radius, data.radius + (data.kind == ShapeKind::Segment ? data.halfLength : 0), data.radius} : Vector3{};
        for (const Vector3& v : hull ? hull->vertices() : std::vector<Vector3>{}) reach = {std::max(reach.x, std::abs(v.x)), std::max(reach.y, std::abs(v.y)), std::max(reach.z, std::abs(v.z))};
        for (Real v : {reach.x, reach.y, reach.z}) halfExtent.push_back(float(v));
        friction.push_back(float(part.friction)), restitution.push_back(float(part.restitution)), bodyOf.push_back(body), parts.push_back(part);
    }
};

namespace {

// Ведомые тела сцены: без массы, названные в led или уже со скоростью.
template <class Motion> std::vector<char> ledOf(const std::vector<Body>& bodies, const std::vector<Motion>& motion, const std::vector<int>& led) {
    std::vector<char> flags(bodies.size(), 0);
    const auto moving = [](const float* v) { return std::any_of(v, v + 3, [](float x) { return x != 0; }); };
    for (size_t i = 0; i < bodies.size(); ++i) flags[i] = bodies[i].isStatic() && (moving(motion[i].velocity) || moving(motion[i].spin));
    for (int body : led) {
        if (body < 0 || size_t(body) >= bodies.size() || !bodies[size_t(body)].isStatic()) throw std::runtime_error("CubeSystem: ведомое тело — тело без массы");
        flags[size_t(body)] = 1;
    }
    return flags;
}

// Тела с массой, за ними ведомые (их номера больше — пару с ведомым заводит тело с массой, cubePairCount), затем неподвижные.
template <class Motion> HostScene hostScene(const std::vector<Body>& bodies, const std::vector<Motion>& motion, const std::vector<char>& led) {
    HostScene scene;
    scene.order.resize(bodies.size());
    for (int pass = 0; pass < 3; ++pass)
        for (size_t i = 0; i < bodies.size(); ++i)
            if ((!bodies[i].isStatic() ? 0 : led[i] ? 1 : 2) == pass) scene.order[i] = int(scene.inverseMass.size()), scene.add(bodies[i], motion[i], pass < 2);
    scene.table = ShapeTable::of(scene.parts);
    return scene;
}

// Постоянные кадра. Наибольший запас поиска точек — 2,5 наибольших охвата кусков: брусок куска растёт на свой путь за кадр не
// больше чем на половину запаса (куб с ребром 10 см — до 6 м/с при 60 кадрах в секунду). Ячейка сетки здесь наименьшая — два
// наибольших полуребра и speculative, куски стоят вдоль осей; кадр берёт свою по наибольшему бруску (fitGrid). Сетка охватывает
// подвижные куски с запасом в метр и две наибольшие ячейки; вышедшие куски ложатся в крайние ячейки.
ConstantsF constantsOf(const HostScene& scene, const CubeSystem::Settings& s) {
    float radius = 0, widest = 0, low[3] = {1e30f, 1e30f, 1e30f}, high[3] = {-1e30f, -1e30f, -1e30f};
    for (int i = 0; i < scene.dynamicPieces; ++i) {
        const float* h = &scene.halfExtent[size_t(3 * i)];
        radius = std::max(radius, std::sqrt(h[0] * h[0] + h[1] * h[1] + h[2] * h[2])), widest = std::max({widest, h[0], h[1], h[2]});
        for (int a = 0; a < 3; ++a) low[a] = std::min(low[a], scene.piecePosition[size_t(3 * i + a)]), high[a] = std::max(high[a], scene.piecePosition[size_t(3 * i + a)]);
    }
    const float maxMargin = 2.5f * radius, cell = 2 * widest + s.speculative, pad = 1 + 2 * (2 * radius + maxMargin);
    const auto cellsAlong = [&](int a) { return int(std::ceil((high[a] - low[a] + 2 * pad) / cell)); };
    return {{low[0] - pad, low[1] - pad, low[2] - pad}, cell, cellsAlong(0), cellsAlong(1), cellsAlong(2), cell / 2, cell, 0, 0, 0, maxMargin, s.speculative,
            float(kContactDistance), float(kOnBoundary), s.recycleDistance, s.carryImpulses ? 1 : 0, {s.gravity[0], s.gravity[1], s.gravity[2]}};
}

// Настройки, с которыми кадр не идёт.
void checkSettings(const CubeSystem::Settings& s, const HostScene& scene, const std::vector<char>& led) {
    if (scene.dynamic == 0) throw std::runtime_error("CubeSystem: подвижных тел нет");
    // Проход по опорам считает опорой только неподвижное тело (одна запись на все, cubeSolveIslands).
    if (s.shockPropagation && std::any_of(led.begin(), led.end(), [](char flag) { return flag != 0; }))
        throw std::runtime_error("CubeSystem: ведомые тела — без прохода по опорам");
    // Острова по цветам общей раскраски решали бы пары одной группы (одни тела) разом.
    if (scene.bodyOf.size() != scene.inverseMass.size() && s.islandPairs > 0 && !s.islandColors)
        throw std::runtime_error("CubeSystem: у составных тел острова красятся заново");
    if (s.rigidPairs != 0 && (s.rigidPairs < kWarpPairs || s.islandPairs < kWarpPairs))
        throw std::runtime_error("CubeSystem: жёсткое решение — для островов не меньше пачки на варп (rigidPairs и islandPairs — от 32)");
    if (s.sleepSpeed > 0 && s.islandPairs <= 0) throw std::runtime_error("CubeSystem: сон — по островам (islandPairs больше нуля)");
}

// Размеры записей модуля float (cubeLayout): пара решателя — горячая и холодная записи, площадка; пачка широкого решателя — пар в
// ней и байт (только у процессора, у карты нули). Зеркала процессора обязаны совпасть с ядрами байт в байт.
struct Layout {
    int pairBytes, patchBytes, extraBytes, packWidth, packBytes;
};

Layout layoutOf(const Device& device) {
    DeviceArray<int> sizes(device, 9);
    void* layout[] = {sizes.argument()};
    device.launch(device.function("cubeLayout"), 1, layout), device.synchronize();
    std::vector<int> got;
    sizes.download(got);
    if (got[1] != int(sizeof(ConstantsF)) || got[2] != kStateFloats * int(sizeof(float)) || got[4] != int(sizeof(StepF)) || got[5] != int(sizeof(IslandStepF)))
        throw std::runtime_error("CubeSystem: раскладка модуля float не та");
    return {got[0], got[3], got[6], got[7], got[8]};
}

// Бруски сцены — тела движка (Body::box) в той же позе; бруски одного размера делят одну форму: таблица форм не растёт с
// числом тел.
std::vector<Body> bodiesOf(const std::vector<CubeSystem::Box>& boxes) {
    std::map<std::array<float, 3>, std::shared_ptr<const ConvexShape>> shapes;
    std::vector<Body> bodies;
    for (const CubeSystem::Box& box : boxes) {
        Body body = Body::box({box.half[0], box.half[1], box.half[2]}, box.density);
        body.shape = shapes.emplace(std::array<float, 3>{box.half[0], box.half[1], box.half[2]}, body.shape).first->second;
        body.position = {box.position[0], box.position[1], box.position[2]};
        body.orientation = {box.orientation[0], box.orientation[1], box.orientation[2], box.orientation[3]};
        body.friction = box.friction, body.restitution = box.restitution;
        bodies.push_back(body);
    }
    return bodies;
}

} // namespace

// Сцена на карте — сцена процессора как есть; позы кусков в мире и их бруски ставят ядра кадра (cubePlacePieces, cubePieceExtent).
CubeSystem::Buffers::Scene::Scene(const Device& d, const HostScene& s)
    : position(d, s.position.size()), orientation(d, s.orientation.size()), state(d, s.state.size()), inverseMass(d, s.inverseMass.size()),
      inverseInertia(d, s.inverseInertia.size()), bodyOf(d, s.bodyOf.size()), firstPiece(d, s.firstPiece.size()), placement(d, s.placement.size()),
      placementTurn(d, s.placementTurn.size()), piecePosition(d, s.placement.size()), pieceOrientation(d, s.placementTurn.size()),
      halfExtent(d, s.halfExtent.size()), extent(d, s.halfExtent.size()), friction(d, s.friction.size()), restitution(d, s.restitution.size()),
      shapeOf(d, s.table.shapeOf.size()), shapes(d, s.table.shapes.size()), hulls(d, s.table.hulls.size()), vertices(d, 3 * s.table.vertices.size()),
      faces(d, s.table.faces.size()), loops(d, s.table.loops.size()), edges(d, s.table.edges.size()) {
    position.upload(s.position), orientation.upload(s.orientation), state.upload(s.state), inverseMass.upload(s.inverseMass);
    inverseInertia.upload(s.inverseInertia), bodyOf.upload(s.bodyOf), firstPiece.upload(s.firstPiece), placement.upload(s.placement);
    placementTurn.upload(s.placementTurn), halfExtent.upload(s.halfExtent), friction.upload(s.friction), restitution.upload(s.restitution);
    shapeOf.upload(s.table.shapeOf), shapes.upload(narrowShapes(s.table.shapes)), hulls.upload(s.table.hulls), vertices.upload(narrow(s.table.vertices, 3));
    faces.upload(narrowFaces(s.table.faces)), loops.upload(s.table.loops), edges.upload(s.table.edges);
}

// Массивы кадра: сцена и память шагов (конструктор группы — в файле её шага); аргументы ядер — адреса массивов сцены.
CubeSystem::Buffers::Buffers(const Device& d, const HostScene& s, const ConstantsF& k, int capacity, int pairBytes, int patchBytes, int extraBytes,
                             int rigidPairs)
    : scene(d, s), broad(d, k, s.dynamicPieces, capacity), contacts(d, capacity, pairBytes, patchBytes, extraBytes),
      colors(d, s.dynamic, capacity, pairBytes, extraBytes), islands(d, s.dynamic, capacity, rigidPairs),
      blockSums(d, blockSumsFor(size_t(capacity))), broken(d, 1),
      rigid{scene.position.pointer<Vector3>(), scene.orientation.pointer<Quaternion>(), scene.state.pointer<SolverState>(), scene.inverseMass.pointer<Real>(),
            scene.inverseInertia.pointer<Vector3>(), scene.bodyOf.pointer(), scene.firstPiece.pointer(), scene.placement.pointer<Vector3>(),
            scene.placementTurn.pointer<Quaternion>(), scene.piecePosition.pointer<Vector3>(), scene.pieceOrientation.pointer<Quaternion>(),
            scene.halfExtent.pointer<Vector3>(), scene.friction.pointer<Real>(), scene.restitution.pointer<Real>(), scene.extent.pointer<Vector3>(),
            scene.shapeOf.pointer(), s.dynamic, int(s.inverseMass.size()), s.dynamicPieces, int(s.bodyOf.size()), s.massive},
      hullArrays{scene.shapes.pointer<ShapeData>(), scene.hulls.pointer(), scene.vertices.pointer<Vector3>(), scene.faces.pointer<HullFace>(),
                 scene.loops.pointer(), scene.edges.pointer()},
      constants(k) {}

// Места пар — под capacity пар (больше прежнего): массивы по номерам и по местам пар растут, каждая группа — свои; их числа —
// прошлый кадр, цвета, импульсы — сохраняются.
void CubeSystem::Buffers::growPairs(size_t capacity) {
    broad.grow(capacity), contacts.grow(capacity), colors.grow(capacity), islands.grow(capacity);
    if (const size_t sums = blockSumsFor(capacity); sums > blockSums.bytes() / sizeof(int)) blockSums.grow(sums);
}

// Сумм блоков префиксной суммы — на самый длинный ряд: ячейки, подвижные куски или места пар.
size_t CubeSystem::Buffers::blockSumsFor(size_t capacity) const {
    return std::max({broad.start.bytes(), broad.pairStart.bytes(), capacity * sizeof(int)}) / sizeof(int) / kScanBlock + 1;
}

CubeSystem::CubeSystem(const std::vector<Box>& boxes, const Settings& settings)
    : CubeSystem(bodiesOf(boxes), [&] {
          std::vector<Motion> motion(boxes.size());
          for (size_t i = 0; i < boxes.size(); ++i) std::copy_n(boxes[i].velocity, 3, motion[i].velocity), std::copy_n(boxes[i].spin, 3, motion[i].spin);
          return motion;
      }(), settings, {}, {}) {}

CubeSystem::CubeSystem(const std::vector<Body>& bodies, const Settings& settings, const JointSet& joints, const std::vector<int>& led)
    : CubeSystem(bodies, [&] {
          std::vector<Motion> motion;
          for (const Body& body : bodies) {
              const Vector3 v = body.linearVelocity(), w = body.angularVelocity();
              motion.push_back({{float(v.x), float(v.y), float(v.z)}, {float(w.x), float(w.y), float(w.z)}});
          }
          return motion;
      }(), settings, joints, led) {}

namespace {

// Есть ли в сцене подвижные тела с отношением масс, при котором опору и трение острова ищут вместе (kGripRatio в kernels/CubeGrip.h —
// по касающимся парам; здесь — по всей сцене).
bool unevenMasses(const HostScene& scene) {
    constexpr float kUnevenMasses = 50;
    float lightest = 0, heaviest = 0; // обратные массы
    for (const float inverse : scene.inverseMass)
        if (inverse > 0) lightest = std::max(lightest, inverse), heaviest = heaviest > 0 ? std::min(heaviest, inverse) : inverse;
    return lightest >= kUnevenMasses * heaviest && heaviest > 0;
}

} // namespace

CubeSystem::CubeSystem(const std::vector<Body>& bodies, const std::vector<Motion>& motion, const Settings& settings, const JointSet& joints,
                       const std::vector<int>& led)
    : m_device(kKernelsFloatPtx, settings.onProcessor ? CudaDriver::host() : CudaDriver::shared()), m_settings(settings), m_kernels(std::make_unique<Kernels>(m_device)) {
    const std::vector<char> ledBodies = ledOf(bodies, motion, led);
    const HostScene scene = hostScene(bodies, motion, ledBodies);
    if (std::any_of(ledBodies.begin(), ledBodies.end(), [](char flag) { return flag != 0; })) m_settings.rigidPairs = 0;
    checkSettings(m_settings, scene, ledBodies);
    const Layout layout = layoutOf(m_device);
    const ConstantsF constants = constantsOf(scene, m_settings);
    m_dynamic = scene.dynamic, m_massive = scene.massive, m_count = int(scene.inverseMass.size()), m_dynamicPieces = scene.dynamicPieces, m_pieces = int(scene.bodyOf.size());
    m_capacity = m_settings.pairsPerBody * m_dynamicPieces, m_bodyOf = scene.bodyOf;
    for (const Body& part : scene.parts) m_pieceShapes.push_back(part.shape);
    m_cells = constants.nx * constants.ny * constants.nz, m_smallestCell = constants.cell, m_gridCells[0] = constants.nx, m_gridCells[1] = constants.ny, m_gridCells[2] = constants.nz;
    m_pairWords = layout.pairBytes / int(sizeof(unsigned)), m_extraWords = layout.extraBytes / int(sizeof(unsigned));
    m_restitution = std::any_of(scene.restitution.begin(), scene.restitution.end(), [](float e) { return e > 0; });
    m_uneven = unevenMasses(scene);
    m_rigidMemory = m_settings.rigidPairs > 0 ? 64 * m_settings.rigidPairs : 1; // не от m_capacity: места пар растут по ходу
    m_buffers = std::make_unique<Buffers>(m_device, scene, constants, m_capacity, layout.pairBytes, layout.patchBytes, layout.extraBytes, m_rigidMemory);
    if (Buffers& b = *m_buffers; layout.packWidth > 0)
        m_wide = std::make_unique<CubeWide>(m_device, layout.packWidth, layout.packBytes,
                                           WideArrays{&b.rigid, b.colors.colored.argument(), b.colors.coloredExtra.argument(), b.islands.inIsland.argument(),
                                                      b.colors.chain.argument(), b.colors.groupSlots.argument()});
    attach(bodies, scene.order, scene.filter, joints);
    void* place[] = {&m_buffers->rigid};
    m_device.launch(m_kernels->placePieces, m_pieces, place);
}

// Модули рядом с кадром — сочленения, фильтры столкновений, сон, правки тел: их массивы входят в аргумент ядер (RigidArrays).
// order — места тел сцены на карте.
void CubeSystem::attach(const std::vector<Body>& bodies, const std::vector<int>& order, const std::vector<CollisionFilter>& filter, const JointSet& joints) {
    RigidArrays& rigid = m_buffers->rigid;
    if (!joints.empty()) {
        m_joints = std::make_unique<CubeJoints>(m_device, joints, bodies, order, m_dynamic);
        rigid.joined = m_joints->joined(), rigid.joinedCount = m_joints->joinedCount();
    }
    if (std::any_of(filter.begin(), filter.end(), [](const CollisionFilter& f) { return f.group > 0 || f.ignores != 0; })) {
        m_filters = std::make_unique<DeviceArray<CollisionFilter>>(m_device, filter.size());
        m_filters->upload(filter), rigid.filter = m_filters->pointer();
    }
    std::vector<int> rounded(size_t(m_dynamic), 0);
    for (size_t i = 0; i < bodies.size(); ++i)
        if (order[i] < m_dynamic && bodies[i].partCount() == 1 && bodies[i].part(0).shape && !bodies[i].part(0).shape->hull()) rounded[size_t(order[i])] = 1;
    if (std::any_of(rounded.begin(), rounded.end(), [](int flag) { return flag != 0; }))
        m_rounded = std::make_unique<DeviceArray<int>>(m_device, rounded.size()), m_rounded->upload(rounded), rigid.rounded = m_rounded->pointer();
    if (m_settings.sleepSpeed > 0) {
        m_sleep = std::make_unique<CubeSleep>(m_device, m_dynamic, m_settings.sleepSpeed, m_settings.sleepTime, m_settings.wakeDepth);
        rigid.rest = m_sleep->rest().pointer<Real>(), rigid.asleep = m_sleep->asleep().pointer();
    }
    Buffers::Scene& scene = m_buffers->scene;
    m_bodies = std::make_unique<CubeBodies>(m_device, CubeBodies::Arrays{scene.position, scene.orientation, scene.state, m_sleep ? &m_sleep->rest() : nullptr,
                                                                       m_sleep ? &m_sleep->asleep() : nullptr},
                                           &rigid, bodies, order, m_dynamic);
}

CubeSystem::~CubeSystem() = default;

// Префиксная сумма n счётчиков counts в starts (ядра grid* — общие с шарами).
void CubeSystem::scan(void* counts, void* starts, int n) {
    int blocks = (n + kScanBlock - 1) / kScanBlock;
    void* inBlocks[] = {counts, starts, m_buffers->blockSums.argument(), &n};
    m_device.launch(m_kernels->scanBlocks, n, inBlocks, kScanBlock);
    void* sums[] = {m_buffers->blockSums.argument(), &blocks};
    m_device.launch(m_kernels->scanSums, 1, sums, 1);
    void* offsets[] = {starts, m_buffers->blockSums.argument(), &n};
    m_device.launch(m_kernels->addOffsets, n, offsets, 256);
}

// Кадр: начало кадра тел и бруски кусков, ячейка сетки по ним, сетка, пары, площадки, раскраска, подшаги, поза конца кадра и позы кусков.
// Перед ним — правки тел, сделанные снаружи: силы уходят на карту, а куски тел, чью позу меняли, встают на новые места.
void CubeSystem::step(float dt, const std::function<void(Stage)>& after) {
    const auto mark = [&](Stage stage) { if (after) after(stage); };
    Buffers& b = *m_buffers;
    void* bodies[] = {&b.rigid};
    void* pieces[] = {&b.rigid, &b.constants, &dt, b.broad.reach.argument()};
    if (m_bodies->begin()) m_device.launch(m_kernels->placePieces, m_pieces, bodies);
    b.broad.reach.upload({0u, 0u});
    m_device.launch(m_kernels->frameStart, m_count, bodies), m_device.launch(m_kernels->pieceExtent, m_pieces, pieces);
    fitGrid(), sortByCell(), ++m_frame;
    // Кадр без живых пар после такого же повторяет его: пары, точки, цвета и острова — прежние, пересчёт дал бы те же числа.
    const bool live = countPairs(), fresh = live || !m_still;
    if (fresh) b.current = 1 - b.current, writePairs();
    mark(Stage::Pairs);
    if (fresh) findPatches(dt, 1 - b.current);
    mark(Stage::Manifolds);
    if (fresh) m_touching = compact(), color(m_touching);
    mark(Stage::Coloring);
    m_still = !live, m_repeated += !fresh;
    substeps(dt);
    void* grid[] = {b.broad.start.pointer(), b.broad.cellCount.pointer(), b.broad.cellRecords.pointer()}; // CellGrid ядра
    void* ends[] = {&b.rigid, &b.constants, grid};
    m_device.launch(m_kernels->frameEnd, m_dynamic, ends), m_device.launch(m_kernels->placePieces, m_pieces, bodies);
    if (m_sleep) m_sleep->count(&b.rigid, dt);
    m_bodies->end();
    mark(Stage::Solve);
}

void CubeSystem::setDrive(int joint, bool holdSpeed, float driveSpeed, float driveStrength) {
    if (!m_joints) throw std::runtime_error("CubeSystem: в сцене нет сочленений");
    m_joints->setDrive(joint, holdSpeed, driveSpeed, driveStrength);
}

void CubeSystem::poses(std::vector<float>& position, std::vector<float>& orientation) const {
    m_buffers->scene.piecePosition.download(position), m_buffers->scene.pieceOrientation.download(orientation);
}

std::vector<float> CubeSystem::halfExtents() const {
    std::vector<float> half;
    m_buffers->scene.halfExtent.download(half);
    return half;
}

std::vector<CubeSystem::State> CubeSystem::states() const { return m_bodies->states(); }

} // namespace kp::gpu
