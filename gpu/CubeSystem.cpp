#include "CubeSystem.h"

#include "CubeBodies.h"
#include "CubeJoints.h"
#include "CubeSleep.h"
#include "CubeWide.h"
#include "FloatData.h"
#include "ShapeTable.h"
#include "kernels/Cubes.h"

#include <collision/ContactPair.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <numeric>
#include <stdexcept>

extern const char kKernelsFloatPtx[];

namespace kp::gpu {
namespace {

constexpr int kScanBlock = 1024; // как в Kernels.cu
constexpr int kMaxRounds = 255;  // раундов раскраски: на номер раунда в ключе заявки восемь бит; этот номер — «остаток в переполнение» (CubeKernels.cu)
constexpr int kMaxColors = 64;   // цветов: маска занятых цветов тела — 64 бита
constexpr int kOverflow = 64;    // цвет переполнения (CubeKernels.cu): его пары решает одна нить по очереди
constexpr int kFoundPairs = 16;  // соседей куска, запоминаемых счётом пар (CubeKernels.cu)
constexpr int kColorSlots = kMaxColors + 1;
constexpr int kRoundBatch = 8;   // раундов между проверками, все ли пары окрашены
constexpr int kWarpPairs = 32, kWarpBodies = 64; // пачка островов на варп: пар и подвижных тел не больше (как в CubeKernels.cu)
constexpr int kRigidTurns = 256;                 // шагов жёсткого решения нормалей острова на подшаг — не больше
constexpr int kRowFloats = 12;                   // чисел на пару в жёстком решении (kRow в CubeKernels.cu)
constexpr int kStripes = 64, kStripe = 16;       // счётчик площадок без поиска — по полосам (как в CubeKernels.cu)
constexpr int kReusedInts = kStripe * (kStripes + 1); // первая строка — три общих числа, дальше полосы

// Площадок без поиска с прошлого отчёта: общее число (кадры без пересчёта) и полосы.
int reusedOf(const std::vector<int>& counters) {
    int total = counters[0];
    for (int stripe = 1; stripe <= kStripes; ++stripe) total += counters[size_t(kStripe * stripe)];
    return total;
}
constexpr float kTwoPi = 6.28318530717958647f;

struct Float3 {
    float x, y, z;
};
// Зеркала структур модуля float: CubeConstants (kernels/Cubes.h), Softness, SolverStep и IslandStep (CubeKernels.cu); раскладку
// сверяет cubeLayout.
struct ConstantsF {
    Float3 lower;
    float cell;
    int nx, ny, nz;
    float split, cellLarge;
    int nxLarge, nyLarge, nzLarge;
    float maxMargin, speculative, touching, boundary, recycle;
    int carry;
};
struct SoftnessF {
    float biasRate, massScale, impulseScale;
};
struct StepF {
    float inverseH, contactSpeed, restitutionThreshold;
    SoftnessF contact, fixed;
};
// Зеркало IslandStep (CubeKernels.cu): подшаги малого острова.
struct IslandStepF {
    StepF step;
    Float3 gravity;
    float h, damping, maxSpeed, supportBand;
    int substeps, restitutionIterations, warmStart, relax, recolor, rigidTurns;
};

// Мягкость пружины с частотой hertz и затуханием zeta на шаге h (Box3D b3MakeSoft).
SoftnessF softness(float hertz, float zeta, float h) {
    if (hertz == 0) return {0, 1, 0};
    const float omega = kTwoPi * hertz, a1 = 2 * zeta + h * omega, a2 = h * omega * a1, a3 = 1 / (1 + a2);
    return {omega / a1, a2 * a3, a3};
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
        for (int k = 0; k < body.partCount(); ++k) addPiece(body.part(k), at);
        dynamic += moves, dynamicPieces += moves ? body.partCount() : 0, massive += !body.isStatic();
    }

private:
    // Кусок: поза в осях тела, охват — брусок в осях куска, вмещающий вершины оболочки (у бруска — он сам).
    void addPiece(const Body& part, int body) {
        const ConvexHull* hull = part.shape ? part.shape->hull() : nullptr;
        if (!hull) throw std::runtime_error("CubeSystem: форма тела — не выпуклая оболочка");
        const HullView view = viewOf(*hull);
        if (view.vertexCount > kHullVertices || view.faceCount > kHullFaces) throw std::runtime_error("CubeSystem: оболочка больше, чем берёт ядро");
        const Transform local = part.placed ? part.placement : Transform{}, world = part.pose();
        for (Real v : {local.position.x, local.position.y, local.position.z}) placement.push_back(float(v));
        for (Real v : {world.position.x, world.position.y, world.position.z}) piecePosition.push_back(float(v));
        for (Real v : {local.orientation.w, local.orientation.x, local.orientation.y, local.orientation.z}) placementTurn.push_back(float(v));
        Vector3 reach;
        for (const Vector3& v : hull->vertices()) reach = {std::max(reach.x, std::abs(v.x)), std::max(reach.y, std::abs(v.y)), std::max(reach.z, std::abs(v.z))};
        for (Real v : {reach.x, reach.y, reach.z}) halfExtent.push_back(float(v));
        friction.push_back(float(part.friction)), restitution.push_back(float(part.restitution)), bodyOf.push_back(body), parts.push_back(part);
    }
};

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
            float(kContactDistance), float(kOnBoundary), s.recycleDistance, s.carryImpulses ? 1 : 0};
}

// Острова — тела, связанные парами с точками (неподвижное тело острова не связывает): объединение множеств с укорочением
// путей. Пары — номера кусков, bodyOf — их тела. Ответ — пар с точками в каждом острове.
std::vector<int> islandsOf(const std::vector<int>& pieces, const std::vector<int>& bodyOf, const std::vector<int>& active, int total, int dynamic) {
    std::vector<int> pairs(pieces.size());
    for (size_t k = 0; k < 2 * size_t(total); ++k) pairs[k] = bodyOf[size_t(pieces[k])]; // дальше total — не записано
    std::vector<int> parent(static_cast<size_t>(dynamic)), pairsIn(static_cast<size_t>(dynamic), 0), sizes;
    std::iota(parent.begin(), parent.end(), 0);
    const auto root = [&](int x) {
        while (parent[size_t(x)] != x) x = parent[size_t(x)] = parent[size_t(parent[size_t(x)])];
        return x;
    };
    for (int at = 0; at < total; ++at)
        if (active[size_t(at)] && pairs[size_t(2 * at + 1)] < dynamic) {
            const int a = root(pairs[size_t(2 * at)]), b = root(pairs[size_t(2 * at + 1)]);
            parent[size_t(std::max(a, b))] = std::min(a, b);
        }
    for (int at = 0; at < total; ++at)
        if (active[size_t(at)]) ++pairsIn[size_t(root(pairs[size_t(2 * at)]))];
    for (int n : pairsIn)
        if (n > 0) sizes.push_back(n);
    return sizes;
}

// Пар с точками у самого занятого подвижного тела. Пары одного тела не решаются разом — это наибольшая степень вершины в графе
// «тела — пары», нижняя граница числа цветов рёберной раскраски (верхняя у мультиграфа — ⌊3Δ/2⌋: Shannon, 1949): очередь прохода не короче.
int busiestOf(const std::vector<int>& pieces, const std::vector<int>& bodyOf, const std::vector<int>& active, int total, int dynamic) {
    std::vector<int> pairsAt(static_cast<size_t>(dynamic), 0);
    for (int at = 0; at < total; ++at)
        for (int side = 0; side < 2 && active[size_t(at)]; ++side)
            if (const int body = bodyOf[size_t(pieces[size_t(2 * at + side)])]; body < dynamic) ++pairsAt[size_t(body)];
    return *std::max_element(pairsAt.begin(), pairsAt.end());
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

struct CubeSystem::Kernels {
    Function frameStart, placePieces, pieceExtent, groupStarts, groupLeaders, gridClear, gridCount, scanBlocks, scanSums, addOffsets, gridScatter, gridSortRanges, cellRecords, pairCount, pairWrite, sortPairs, manifolds, repeatDepths,
        integrateVelocities, integratePositions, frameEnd, compact, inherit, clearClaims, claim, takeColor, colorCount, colorScatter, overflowFlags, copyPairs,
        solvePairs, sumGroups, solveOverflow, broken,
        islandReset, islandUnite, islandBodies, islandPairs, islandSmall, islandSizes, islandScatterBodies, islandScatterPairs, solveIslands;
    explicit Kernels(const Device& d)
        : frameStart(d.function("cubeFrameStart")), placePieces(d.function("cubePlacePieces")), pieceExtent(d.function("cubePieceExtent")),
          groupStarts(d.function("cubeGroupStarts")), groupLeaders(d.function("cubeGroupLeaders")),
          gridClear(d.function("gridClear")), gridCount(d.function("cubeGridCount")),
          scanBlocks(d.function("gridScanBlocks")), scanSums(d.function("gridScanSums")), addOffsets(d.function("gridAddOffsets")),
          gridScatter(d.function("gridScatter")), gridSortRanges(d.function("gridSortRanges")), cellRecords(d.function("cubeCellRecords")),
          pairCount(d.function("cubePairCount")), sortPairs(d.function("cubeSortPairs")),
          pairWrite(d.function("cubePairWrite")), manifolds(d.function("cubeManifolds")), repeatDepths(d.function("cubeRepeatDepths")),
          integrateVelocities(d.function("cubeIntegrateVelocities")),
          integratePositions(d.function("cubeIntegratePositions")), frameEnd(d.function("cubeFrameEnd")),  compact(d.function("cubeCompact")), inherit(d.function("cubeInheritColors")), clearClaims(d.function("cubeClearClaims")),
          claim(d.function("cubeClaim")), takeColor(d.function("cubeTakeColor")), colorCount(d.function("cubeColorCount")),
          colorScatter(d.function("cubeColorScatter")), overflowFlags(d.function("cubeOverflowFlags")), copyPairs(d.function("cubeCopyPairs")),
          solvePairs(d.function("cubeSolvePairs")), sumGroups(d.function("cubeSumGroups")), solveOverflow(d.function("cubeSolveOverflow")),
          broken(d.function("cubeBroken")),
          islandReset(d.function("cubeIslandReset")), islandUnite(d.function("cubeIslandUnite")), islandBodies(d.function("cubeIslandBodies")),
          islandPairs(d.function("cubeIslandPairs")), islandSmall(d.function("cubeIslandSmall")), islandSizes(d.function("cubeIslandSizes")),
          islandScatterBodies(d.function("cubeIslandScatterBodies")), islandScatterPairs(d.function("cubeIslandScatterPairs")),
          solveIslands(d.function("cubeSolveIslands")) {}
};

// Массивы на карте. Тела, куски и формы — из сцены; сетка — по ячейкам; пары — по ёмкости capacity, пара решателя — pairBytes.
struct CubeSystem::Buffers {
    DeviceArray<float> position, orientation, state, inverseMass, inverseInertia;
    DeviceArray<int> bodyOf, firstPiece;
    DeviceArray<float> placement, placementTurn, piecePosition, pieceOrientation, halfExtent, extent, friction, restitution;
    DeviceArray<int> shapeOf;
    DeviceArray<ShapeDataF> shapes;
    DeviceArray<HullRecord> hulls;
    DeviceArray<float> vertices;
    DeviceArray<HullFaceF> faces;
    DeviceArray<int> loops;
    DeviceArray<HullEdge> edges;
    DeviceArray<int> cellCount, fill, start, cellOf, order, pairsOf, pairStart, blockSums, pairs;
    DeviceArray<float> cellRecords; // подвижные куски в порядке ячеек: центр, брусок, номера куска и тела (CellRecord, 8 слов)
    DeviceArray<int> neighbours;    // соседи кусков, найденные счётом пар, — по kFoundPairs на кусок (запись пар их не ищет заново)
    DeviceArray<std::uint8_t> found;              // пары решателя по номерам пар
    DeviceArray<std::uint8_t> colored;            // они же подряд по цветам
    DeviceArray<std::uint8_t> foundExtra, coloredExtra; // холодные записи пар (номера точек, отскок) — так же по номерам и по цветам
    DeviceArray<std::uint8_t> patches[2];         // площадки пар в осях их тел по номерам пар — этого и прошлого кадра
    DeviceArray<int> slotOf[2];                   // место пары по номеру в colored этого и прошлого кадра; −1 — пара без точек
    DeviceArray<int> firstPair[2], pairCount[2];  // номера пар каждого тела
    DeviceArray<int> pairColor[2], inherited;     // цвет пары по номеру этого и прошлого кадра; прошлый цвет пары этого кадра
    int current = 0;
    DeviceArray<int> active, activeStart, list, color, chosen, overflowRank, total, uncolored, reused, live, colorCount, colorStart, colorFill;
    // Группы пар (пары одной пары тел подряд в list): признак начала, его префиксная сумма, места начал, первые пары, их число;
    // начало и число пар групп по цветам; тождество — головы групп без составных тел (группа — пара).
    DeviceArray<int> groupFlag, groupRank, groupHead, groupLeader, groupTotal, groupSlots, identity;
    DeviceArray<int> pairOfSlot; // номер пары на каждом месте списка по цветам — порядок пар малого острова
    DeviceArray<int> chain;      // число пар группы у каждого её места: пару из группы решает solveAlone
    DeviceArray<float> change;   // что пара группы сделала бы одна (PairChange, 19 чисел на место) — только у составных тел
    DeviceArray<int>*head = nullptr, *leader = nullptr; // головы и первые пары групп этого кадра
    DeviceArray<unsigned long long> claim, used; // заявки тел в раунде раскраски и маски их занятых цветов
    // Острова (A2a): корни и признаки тел, тела и пары каждого корня; малые острова подряд — корни, размеры, начала, заполнение;
    // тела и места пар островов подряд; по местам пар — решается ли островом и цвет; пар больших островов по цветам.
    DeviceArray<int> parent, touched, bodiesIn, pairsIn, small, smallStart, islandRoot, islandTotal, bodyCount, pairCountIsland, bodyStart, pairStartIsland,
        bodyFill, pairFill, islandOf, islandBodies, islandPairs, inIsland, slotColor, bigCount, batches;
    DeviceArray<unsigned> deepest, reach;
    // Память больших жёстких островов (IslandMemory в CubeKernels.cu): числа решения и места пар — под rigid пар, отклик и цвета — по телам.
    DeviceArray<float> rigidRows, rigidDv, rigidDw;
    DeviceArray<int> rigidMarks;
    DeviceArray<unsigned long long> rigidUsed;
    DeviceArray<int> broken;
    RigidArrays rigid;
    HullArrays hullArrays;
    ConstantsF constants;
    size_t pairSize, patchSize, extraSize, changeFloats; // байт на пару в записях found, patches и foundExtra; чисел PairChange на место

    Buffers(const Device& d, const HostScene& s, const ConstantsF& k, int capacity, int pairBytes, int patchBytes, int extraBytes, int rigid)
        : position(d, s.position.size()), orientation(d, s.orientation.size()), state(d, s.state.size()), inverseMass(d, s.inverseMass.size()),
          inverseInertia(d, s.inverseInertia.size()), bodyOf(d, s.bodyOf.size()), firstPiece(d, s.firstPiece.size()), placement(d, s.placement.size()), placementTurn(d, s.placementTurn.size()),
          piecePosition(d, s.placement.size()), pieceOrientation(d, s.placementTurn.size()), halfExtent(d, s.halfExtent.size()), extent(d, s.halfExtent.size()),
          friction(d, s.friction.size()),
          restitution(d, s.restitution.size()), shapeOf(d, s.table.shapeOf.size()), shapes(d, s.table.shapes.size()),
          hulls(d, s.table.hulls.size()), vertices(d, 3 * s.table.vertices.size()), faces(d, s.table.faces.size()), loops(d, s.table.loops.size()),
          edges(d, s.table.edges.size()), cellCount(d, 2 * size_t(k.nx * k.ny * k.nz)), fill(d, cellCount.bytes() / sizeof(int)), start(d, fill.bytes() / sizeof(int)),
          cellOf(d, size_t(s.dynamicPieces)), order(d, size_t(s.dynamicPieces)), pairsOf(d, size_t(s.dynamicPieces)), pairStart(d, size_t(s.dynamicPieces)),
          blockSums(d, std::max({start.bytes(), pairStart.bytes(), size_t(capacity) * sizeof(int)}) / sizeof(int) / kScanBlock + 1),
          pairs(d, 2 * size_t(capacity)), cellRecords(d, 8 * size_t(s.dynamicPieces)), neighbours(d, kFoundPairs * size_t(s.dynamicPieces)),
          found(d, size_t(capacity) * size_t(pairBytes)), colored(d, size_t(capacity) * size_t(pairBytes)),
          foundExtra(d, size_t(capacity) * size_t(extraBytes)), coloredExtra(d, size_t(capacity) * size_t(extraBytes)),
          patches{{d, size_t(capacity) * size_t(patchBytes)}, {d, size_t(capacity) * size_t(patchBytes)}},
          slotOf{{d, size_t(capacity)}, {d, size_t(capacity)}}, firstPair{{d, size_t(s.dynamicPieces)}, {d, size_t(s.dynamicPieces)}},
          pairCount{{d, size_t(s.dynamicPieces)}, {d, size_t(s.dynamicPieces)}}, pairColor{{d, size_t(capacity)}, {d, size_t(capacity)}}, inherited(d, size_t(capacity)),
          active(d, size_t(capacity)), activeStart(d, size_t(capacity)),
          list(d, size_t(capacity)), color(d, size_t(capacity)), chosen(d, size_t(capacity)), overflowRank(d, size_t(capacity)), total(d, 1), uncolored(d, 1),
          reused(d, kReusedInts), live(d, 1), colorCount(d, 2 * kColorSlots), colorStart(d, 2 * kColorSlots), colorFill(d, 2 * kColorSlots), groupFlag(d, size_t(capacity)),
          groupRank(d, size_t(capacity)), groupHead(d, size_t(capacity)), groupLeader(d, size_t(capacity)), groupTotal(d, 1), groupSlots(d, 2 * size_t(capacity)),
          identity(d, size_t(capacity)), pairOfSlot(d, size_t(capacity)), chain(d, size_t(capacity)),
          change(d, 19 * (s.bodyOf.size() == s.inverseMass.size() ? 1 : size_t(capacity))), claim(d, size_t(s.dynamic)), used(d, size_t(s.dynamic)),
          parent(d, size_t(s.dynamic)), touched(d, size_t(s.dynamic)), bodiesIn(d, size_t(s.dynamic)), pairsIn(d, size_t(s.dynamic)), small(d, size_t(s.dynamic)),
          smallStart(d, size_t(s.dynamic)), islandRoot(d, size_t(s.dynamic)), islandTotal(d, 1), bodyCount(d, size_t(s.dynamic)), pairCountIsland(d, size_t(s.dynamic)),
          bodyStart(d, size_t(s.dynamic)), pairStartIsland(d, size_t(s.dynamic)), bodyFill(d, size_t(s.dynamic)), pairFill(d, size_t(s.dynamic)),
          islandOf(d, size_t(s.dynamic)), islandBodies(d, size_t(s.dynamic)), islandPairs(d, size_t(capacity)), inIsland(d, size_t(capacity)),
          slotColor(d, size_t(capacity)), bigCount(d, kColorSlots), batches(d, 5 * size_t(s.dynamic)), deepest(d, 2), reach(d, 2),
          rigidRows(d, size_t(kRowFloats) * size_t(rigid)), rigidDv(d, rigid > 1 ? 3 * size_t(s.dynamic) : 3), rigidDw(d, rigid > 1 ? 3 * size_t(s.dynamic) : 3),
          rigidMarks(d, 3 * size_t(rigid)), rigidUsed(d, rigid > 1 ? size_t(s.dynamic) : 1), broken(d, 1),
          rigid{position.pointer<Vector3>(), orientation.pointer<Quaternion>(), state.pointer<SolverState>(), inverseMass.pointer<Real>(),
                inverseInertia.pointer<Vector3>(), bodyOf.pointer(), firstPiece.pointer(), placement.pointer<Vector3>(), placementTurn.pointer<Quaternion>(),
                piecePosition.pointer<Vector3>(), pieceOrientation.pointer<Quaternion>(), halfExtent.pointer<Vector3>(), friction.pointer<Real>(),
                restitution.pointer<Real>(), extent.pointer<Vector3>(), shapeOf.pointer(), s.dynamic, int(s.inverseMass.size()), s.dynamicPieces,
                int(s.bodyOf.size()), s.massive},
          hullArrays{shapes.pointer<ShapeData>(), hulls.pointer(), vertices.pointer<Vector3>(), faces.pointer<HullFace>(), loops.pointer(), edges.pointer()},
          constants(k), pairSize(size_t(pairBytes)), patchSize(size_t(patchBytes)), extraSize(size_t(extraBytes)),
          changeFloats(s.bodyOf.size() == s.inverseMass.size() ? 0 : 19) {
        position.upload(s.position), orientation.upload(s.orientation), inverseMass.upload(s.inverseMass), inverseInertia.upload(s.inverseInertia);
        bodyOf.upload(s.bodyOf), firstPiece.upload(s.firstPiece), placement.upload(s.placement), placementTurn.upload(s.placementTurn), halfExtent.upload(s.halfExtent), shapeOf.upload(s.table.shapeOf), shapes.upload(narrowShapes(s.table.shapes)), hulls.upload(s.table.hulls);
        vertices.upload(narrow(s.table.vertices, 3)), faces.upload(narrowFaces(s.table.faces)), loops.upload(s.table.loops), edges.upload(s.table.edges);
        state.upload(s.state), friction.upload(s.friction), restitution.upload(s.restitution);
        deepest.upload({0u, 0u}), reused.upload(std::vector<int>(kReusedInts, 0)), live.upload({0});
        for (DeviceArray<int>* empty : {&pairCount[0], &pairCount[1], &firstPair[0], &firstPair[1]}) empty->upload(std::vector<int>(size_t(s.dynamicPieces), 0));
        islandOf.upload(std::vector<int>(size_t(s.dynamic), -1)), inIsland.upload(std::vector<int>(size_t(capacity), 0)); // без островов — всё по карте
        std::vector<int> iota(static_cast<size_t>(capacity));
        std::iota(iota.begin(), iota.end(), 0), identity.upload(iota);
    }

    // Места пар — под capacity пар (больше прежнего): массивы по номерам и по местам пар растут, их числа — прошлый кадр, цвета,
    // импульсы — сохраняются; хвост inIsland — нули, identity — номера, как при создании.
    void growPairs(size_t capacity) {
        const size_t was = identity.bytes() / sizeof(int);
        const auto per = [&](auto& array, size_t each) { array.grow(capacity * each); };
        per(pairs, 2), per(groupSlots, 2), per(found, pairSize), per(colored, pairSize), per(foundExtra, extraSize), per(coloredExtra, extraSize);
        for (int k = 0; k < 2; ++k) per(patches[k], patchSize), per(slotOf[k], 1), per(pairColor[k], 1);
        for (DeviceArray<int>* one : {&inherited, &active, &activeStart, &list, &color, &chosen, &overflowRank, &groupFlag, &groupRank, &groupHead, &groupLeader,
                                      &identity, &pairOfSlot, &chain, &islandPairs, &inIsland, &slotColor})
            one->grow(capacity);
        if (changeFloats > 0) per(change, changeFloats);
        if (const size_t sums = std::max({start.bytes(), pairStart.bytes(), capacity * sizeof(int)}) / sizeof(int) / kScanBlock + 1; sums > blockSums.bytes() / sizeof(int))
            blockSums.grow(sums);
        std::vector<int> tail(capacity - was, 0);
        inIsland.upload(tail.data(), was, tail.size());
        std::iota(tail.begin(), tail.end(), int(was)), identity.upload(tail.data(), was, tail.size());
    }

};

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

CubeSystem::CubeSystem(const std::vector<Body>& bodies, const std::vector<Motion>& motion, const Settings& settings, const JointSet& joints,
                       const std::vector<int>& led)
    : device_(kKernelsFloatPtx), settings_(settings), kernels_(std::make_unique<Kernels>(device_)) {
    const std::vector<char> ledBodies = ledOf(bodies, motion, led);
    const HostScene scene = hostScene(bodies, motion, ledBodies);
    if (scene.dynamic == 0) throw std::runtime_error("CubeSystem: подвижных тел нет");
    // Жёсткое решение и проход по опорам считают опорой только неподвижное тело (одна запись на все, cubeSolveIslands).
    if ((settings.rigidPairs > 0 || settings.shockPropagation) && std::any_of(ledBodies.begin(), ledBodies.end(), [](char flag) { return flag != 0; }))
        throw std::runtime_error("CubeSystem: ведомые тела — без жёсткого решения островов и прохода по опорам");
    const ConstantsF constants = constantsOf(scene, settings);
    DeviceArray<int> sizes(device_, 9);
    void* layout[] = {sizes.argument()};
    device_.launch(device_.function("cubeLayout"), 1, layout), device_.synchronize();
    std::vector<int> got;
    sizes.download(got);
    if (got[1] != int(sizeof(ConstantsF)) || got[2] != kStateFloats * int(sizeof(float)) || got[4] != int(sizeof(StepF)) || got[5] != int(sizeof(IslandStepF)))
        throw std::runtime_error("CubeSystem: раскладка модуля float не та");
    dynamic_ = scene.dynamic, massive_ = scene.massive, count_ = int(scene.inverseMass.size()), dynamicPieces_ = scene.dynamicPieces, pieces_ = int(scene.bodyOf.size());
    capacity_ = settings.pairsPerBody * dynamicPieces_, bodyOf_ = scene.bodyOf;
    for (const Body& part : scene.parts) pieceShapes_.push_back(part.shape);
    cells_ = constants.nx * constants.ny * constants.nz, smallestCell_ = constants.cell, gridCells_[0] = constants.nx, gridCells_[1] = constants.ny, gridCells_[2] = constants.nz;
    pairWords_ = got[0] / int(sizeof(unsigned)), extraWords_ = got[6] / int(sizeof(unsigned));
    restitution_ = std::any_of(scene.restitution.begin(), scene.restitution.end(), [](float e) { return e > 0; });
    // Острова по цветам общей раскраски решали бы пары одной группы (одни тела) разом.
    if (pieces_ != count_ && settings.islandPairs > 0 && !settings.islandColors) throw std::runtime_error("CubeSystem: у составных тел острова красятся заново");
    if (settings.rigidPairs != 0 && (settings.rigidPairs < kWarpPairs || settings.islandPairs < kWarpPairs))
        throw std::runtime_error("CubeSystem: жёсткое решение — для островов не меньше пачки на варп (rigidPairs и islandPairs — от 32)");
    rigidMemory_ = settings.rigidPairs > 0 ? 64 * settings.rigidPairs : 1; // не от capacity_: места пар растут по ходу
    buffers_ = std::make_unique<Buffers>(device_, scene, constants, capacity_, got[0], got[3], got[6], rigidMemory_);
    if (Buffers& b = *buffers_; got[7] > 0)
        wide_ = std::make_unique<CubeWide>(device_, got[7], got[8],
                                           WideArrays{&b.rigid, b.colored.argument(), b.coloredExtra.argument(), b.inIsland.argument(), b.chain.argument(), b.change.argument()});
    if (!joints.empty()) {
        joints_ = std::make_unique<CubeJoints>(device_, joints, bodies, scene.order, dynamic_);
        buffers_->rigid.joined = joints_->joined(), buffers_->rigid.joinedCount = joints_->joinedCount();
    }
    if (std::any_of(scene.filter.begin(), scene.filter.end(), [](const CollisionFilter& f) { return f.group > 0 || f.ignores != 0; })) {
        filters_ = std::make_unique<DeviceArray<CollisionFilter>>(device_, scene.filter.size());
        filters_->upload(scene.filter), buffers_->rigid.filter = filters_->pointer();
    }
    if (settings.sleepSpeed > 0) {
        if (settings.islandPairs <= 0) throw std::runtime_error("CubeSystem: сон — по островам (islandPairs больше нуля)");
        sleep_ = std::make_unique<CubeSleep>(device_, dynamic_, settings.sleepSpeed, settings.sleepTime, settings.wakeDepth);
        buffers_->rigid.rest = sleep_->rest().pointer<Real>(), buffers_->rigid.asleep = sleep_->asleep().pointer();
    }
    bodies_ = std::make_unique<CubeBodies>(device_, CubeBodies::Arrays{buffers_->position, buffers_->orientation, buffers_->state,
                                                                       sleep_ ? &sleep_->rest() : nullptr, sleep_ ? &sleep_->asleep() : nullptr},
                                           &buffers_->rigid, bodies, scene.order, dynamic_);
    void* place[] = {&buffers_->rigid};
    device_.launch(kernels_->placePieces, pieces_, place);
}

CubeSystem::~CubeSystem() = default;

// Префиксная сумма n счётчиков counts в starts (ядра grid* — общие с шарами).
void CubeSystem::scan(void* counts, void* starts, int n) {
    int blocks = (n + kScanBlock - 1) / kScanBlock;
    void* inBlocks[] = {counts, starts, buffers_->blockSums.argument(), &n};
    device_.launch(kernels_->scanBlocks, n, inBlocks, kScanBlock);
    void* sums[] = {buffers_->blockSums.argument(), &blocks};
    device_.launch(kernels_->scanSums, 1, sums, 1);
    void* offsets[] = {starts, buffers_->blockSums.argument(), &n};
    device_.launch(kernels_->addOffsets, n, offsets, 256);
}

// Сетки кадра по брускам подвижных кусков (reach после cubePieceExtent: наибольший брусок и наибольший без пути за кадр). Кусок,
// чей брусок раздут путём больше чем на четверть, — крупный: крупные куски — в своей сетке с ячейкой в два наибольших бруска,
// остальные — в мелкой с ячейкой в два наибольших бруска обычных кусков. Одна сетка с ячейкой по самому быстрому куску клала в
// ячейку летящей кучи десятки кубов — около тысячи кандидатов в пары на кусок. Сетки в метрах те же, ячеек вдоль осей не больше,
// чем при наименьшей ячейке; ячейки крупной нумеруются после ячеек мелкой.
void CubeSystem::fitGrid() {
    Buffers& b = *buffers_;
    ConstantsF& k = b.constants;
    std::vector<unsigned> bits;
    b.reach.download(bits);
    float widest, plain;
    std::memcpy(&widest, &bits[0], sizeof(widest)), std::memcpy(&plain, &bits[1], sizeof(plain));
    k.split = 1.25f * plain;
    k.cell = std::max(2 * std::min(widest, k.split), smallestCell_), k.cellLarge = std::max(2 * widest, smallestCell_);
    const auto along = [&](float cell, int* n) {
        for (int a = 0; a < 3; ++a) n[a] = std::min(gridCells_[a], int(std::ceil(float(gridCells_[a]) * smallestCell_ / cell)));
        return n[0] * n[1] * n[2];
    };
    int small[3], large[3] = {0, 0, 0};
    const int smallCells = along(k.cell, small), largeCells = widest > k.split ? along(k.cellLarge, large) : 0;
    k.nx = small[0], k.ny = small[1], k.nz = small[2], k.nxLarge = large[0], k.nyLarge = large[1], k.nzLarge = large[2];
    cells_ = smallCells + largeCells;
}

// Порядок подвижных кусков по ячейкам: счёт, начала, раздача мест, порядок в ячейке — по номеру куска.
void CubeSystem::sortByCell() {
    Buffers& b = *buffers_;
    ConstantsF& k = b.constants;
    void* clear[] = {b.cellCount.argument(), b.fill.argument(), &cells_};
    device_.launch(kernels_->gridClear, cells_, clear, 256);
    void* count[] = {&b.rigid, &k, b.cellCount.argument(), b.cellOf.argument()};
    device_.launch(kernels_->gridCount, dynamicPieces_, count, 256);
    scan(b.cellCount.argument(), b.start.argument(), cells_);
    void* scatter[] = {b.cellOf.argument(), b.start.argument(), b.fill.argument(), b.order.argument(), &dynamicPieces_};
    device_.launch(kernels_->gridScatter, dynamicPieces_, scatter, 256);
    void* sort[] = {b.start.argument(), b.cellCount.argument(), b.order.argument(), &cells_};
    device_.launch(kernels_->gridSortRanges, cells_, sort, 256);
    void* records[] = {&b.rigid, b.order.argument(), b.cellRecords.argument()};
    device_.launch(kernels_->cellRecords, dynamicPieces_, records, 256);
}

// Пары кусков: число у каждого подвижного куска и места префиксной суммой. Ответ — живой ли кадр (cubePairCount): есть пара, где
// хоть одно тело не стоит, или тронуто спящее тело; без сна стоят только неподвижные тела, и кадр жив всегда.
bool CubeSystem::countPairs() {
    Buffers& b = *buffers_;
    void* count[] = {&b.rigid, &b.constants, b.start.argument(), b.cellCount.argument(), b.cellRecords.argument(), b.pairsOf.argument(), b.neighbours.argument(), &frame_,
                     b.live.argument()};
    device_.launch(kernels_->pairCount, dynamicPieces_, count);
    scan(b.pairsOf.argument(), b.pairStart.argument(), dynamicPieces_);
    // Пар кадра больше мест — места растут с запасом в половину до записи пар: ни одна пара не теряется, а память — по числу пар
    // сцены, а не по худшему случаю на тело (12 мест на куб дождя из 500 000 не помещались в 6 ГБ карты при 3–4 парах на куб).
    if (const int wanted = b.pairStart.at(size_t(dynamicPieces_ - 1)) + b.pairsOf.at(size_t(dynamicPieces_ - 1)); wanted > capacity_)
        capacity_ = wanted + wanted / 2, b.growPairs(size_t(capacity_));
    if (!sleep_) return true;
    std::vector<int> live;
    b.live.download(live);
    return live[0] == frame_;
}

// Запись пар на их места.
void CubeSystem::writePairs() {
    Buffers& b = *buffers_;
    void* write[] = {&b.rigid, &b.constants, b.start.argument(), b.cellCount.argument(), b.cellRecords.argument(), b.pairsOf.argument(), b.neighbours.argument(),
                     b.pairStart.argument(), &capacity_, b.pairs.argument(),
                     b.firstPair[b.current].argument(), b.pairCount[b.current].argument()};
    device_.launch(kernels_->pairWrite, dynamicPieces_, write);
    void* sort[] = {&b.rigid, b.pairs.argument(), b.firstPair[b.current].argument(), b.pairCount[b.current].argument()};
    device_.launch(kernels_->sortPairs, dynamicPieces_, sort);
}

// Пары с точками — подряд; ответ — их число.
int CubeSystem::compact() {
    Buffers& b = *buffers_;
    scan(b.active.argument(), b.activeStart.argument(), capacity_);
    void* args[] = {b.active.argument(), b.activeStart.argument(), &capacity_, b.list.argument(), b.total.argument()};
    device_.launch(kernels_->compact, capacity_, args);
    std::vector<int> total;
    b.total.download(total);
    return total[0];
}

// Раскраска пар с точками: прошлые цвета касавшихся пар (cubeInheritColors), новые пары — раундами (cubeClaim,
// cubeTakeColor) пачками по kRoundBatch, пока не окрашены все.
// Группы пар — пары одной пары тел, подряд в list: начала (cubeGroupStarts), их места (cubeCompact) и первые пары. Без составных
// тел группа — пара: головы — тождество, первые пары — сам список. Ответ — число групп.
int CubeSystem::group(int active) {
    Buffers& b = *buffers_;
    if (pieces_ == count_) return b.head = &b.identity, b.leader = &b.list, active;
    void* starts[] = {b.list.argument(), &active, b.found.argument(), b.groupFlag.argument()};
    device_.launch(kernels_->groupStarts, active, starts), scan(b.groupFlag.argument(), b.groupRank.argument(), active);
    void* heads[] = {b.groupFlag.argument(), b.groupRank.argument(), &active, b.groupHead.argument(), b.groupTotal.argument()};
    device_.launch(kernels_->compact, active, heads);
    std::vector<int> total;
    b.groupTotal.download(total);
    void* leaders[] = {b.list.argument(), b.groupHead.argument(), &total[0], b.groupLeader.argument()};
    device_.launch(kernels_->groupLeaders, total[0], leaders);
    b.head = &b.groupHead, b.leader = &b.groupLeader;
    return total[0];
}

// Раскраска групп пар (по их первым парам): прошлые цвета касавшихся (cubeInheritColors), новые — раундами (cubeClaim,
// cubeTakeColor) пачками по kRoundBatch, пока не окрашены все.
void CubeSystem::color(int active) {
    Buffers& b = *buffers_;
    // Кадр без пар с точками островов не строит, и номера островов тел остались бы прошлыми: тело прошлого малого острова не шло
    // бы ни островом, ни по карте — куб, слетевший с уступа, замирал в воздухе.
    const bool slept = active == 0 && sleep_ && sleep_->wakeAll();
    void* bodies[] = {&b.rigid};
    if (slept) device_.launch(kernels_->frameStart, count_, bodies); // проснувшимся — масса в записи решателя
    if (active == 0 && (islands_ > 0 || slept)) b.islandOf.upload(std::vector<int>(size_t(dynamic_), -1));
    colorCount_.clear(), bigCount_.clear(), islands_ = 0;
    if (active == 0) return;
    int groups = group(active);
    void* clear[] = {b.claim.argument(), b.used.argument(), &dynamic_};
    device_.launch(kernels_->clearClaims, dynamic_, clear);
    int keep = pieces_ == count_ ? 1 : 0; // у составных тел — заново каждый кадр, длинные цепочки первыми (cubeInheritColors, claimKey)
    void* inherit[] = {b.leader->argument(), &groups, b.inherited.argument(), b.found.argument(), &massive_, &keep, b.color.argument(), b.used.argument()};
    device_.launch(kernels_->inherit, groups, inherit);
    int rounds = 0;
    void* claim[] = {b.leader->argument(), &groups, b.color.argument(), b.found.argument(), &massive_, &rounds, b.head->argument(), &active,
                     b.claim.argument(), b.used.argument(), b.chosen.argument()};
    void* take[] = {b.leader->argument(), &groups, b.color.argument(), b.found.argument(), &massive_, &rounds, b.head->argument(), &active,
                    b.claim.argument(), b.used.argument(), b.chosen.argument(), b.uncolored.argument()};
    for (int remaining = groups; remaining > 0;) {
        // Раунды кончились: тела вдавлены друг в друга, у тела сотни пар, а красит оно одну за раунд. Остаток — в переполнение
        // (cubeTakeColor): кадр дороже, но шаг идёт (рой из 100 000 кубов, сходящийся к центру, раньше обрывался исключением).
        if (rounds + kRoundBatch > kMaxRounds) {
            rounds = kMaxRounds;
            device_.launch(kernels_->takeColor, groups, take);
            break;
        }
        for (int r = 0; r < kRoundBatch; ++r, ++rounds) {
            if (r == kRoundBatch - 1) b.uncolored.upload({0});
            device_.launch(kernels_->claim, groups, claim);
            device_.launch(kernels_->takeColor, groups, take);
        }
        std::vector<int> left;
        b.uncolored.download(left);
        remaining = left[0];
    }
    groupByColor(active, groups);
    if (settings_.islandPairs <= 0) bigCount_ = colorCount_;
    else uniteIslands(active), listIslands(active);
}

// Острова кадра (A2a): корни тел — объединением по парам с точками, тела и пары каждого корня, признак малого острова; остров
// тела с сочленением или под внешней силой — большой (CubeJoints::pinIslands, CubeBodies::pinIslands). По ним же решается, какие
// острова кадра спят (CubeSleep::decide): спящий — не малый и не большой.
void CubeSystem::uniteIslands(int active) {
    Buffers& b = *buffers_;
    void* reset[] = {b.parent.argument(), b.touched.argument(), b.bodiesIn.argument(), b.pairsIn.argument(), b.islandOf.argument(), b.bodyFill.argument(),
                     b.pairFill.argument(), &dynamic_};
    device_.launch(kernels_->islandReset, dynamic_, reset);
    Address awake = 0; // без сна ядрам — нулевые указатели вместо счёта покоя, признака сна и счёта пар с нагрузкой
    void* unite[] = {b.colored.argument(), &active, &dynamic_, b.parent.argument(), b.touched.argument(), sleep_ ? sleep_->loaded().argument() : &awake};
    device_.launch(kernels_->islandUnite, active, unite);
    void* bodies[] = {b.parent.argument(), b.touched.argument(), b.bodiesIn.argument(), &dynamic_};
    device_.launch(kernels_->islandBodies, dynamic_, bodies);
    void* pairs[] = {b.colored.argument(), &active, b.parent.argument(), b.pairsIn.argument()};
    device_.launch(kernels_->islandPairs, active, pairs);
    int limit = std::max(std::min(settings_.islandPairs, kWarpPairs), settings_.rigidPairs);
    if (joints_) joints_->pinIslands(b.parent.argument(), b.touched.argument(), b.pairsIn.argument(), limit, sleep_ ? sleep_->rest().argument() : &awake);
    bodies_->pinIslands(b.parent.argument(), b.touched.argument(), b.pairsIn.argument(), limit);
    if (sleep_) sleep_->decide(&b.rigid, b.parent.argument(), b.touched.argument(), b.islandOf.argument(), b.colored.argument(), active);
    void* small[] = {b.bodiesIn.argument(), b.pairsIn.argument(), &dynamic_, &limit, sleep_ ? sleep_->asleep().argument() : &awake, b.small.argument()};
    device_.launch(kernels_->islandSmall, dynamic_, small);
}

// Малые острова подряд: номера по корням, размеры и начала, тела и места пар по островам. Процессор читает число островов и
// пары больших островов по цветам — по ним запускаются cubeSolveIslands и проходы по карте.
void CubeSystem::listIslands(int active) {
    Buffers& b = *buffers_;
    scan(b.small.argument(), b.smallStart.argument(), dynamic_);
    void* compact[] = {b.small.argument(), b.smallStart.argument(), &dynamic_, b.islandRoot.argument(), b.islandTotal.argument()};
    device_.launch(kernels_->compact, dynamic_, compact);
    void* sizes[] = {b.islandRoot.argument(), b.islandTotal.argument(), b.bodiesIn.argument(), b.pairsIn.argument(), &dynamic_, b.bodyCount.argument(),
                     b.pairCountIsland.argument()};
    device_.launch(kernels_->islandSizes, dynamic_, sizes);
    scan(b.bodyCount.argument(), b.bodyStart.argument(), dynamic_), scan(b.pairCountIsland.argument(), b.pairStartIsland.argument(), dynamic_);
    void* bodies[] = {b.parent.argument(), b.touched.argument(), b.small.argument(), b.smallStart.argument(), b.bodyStart.argument(), b.bodyFill.argument(),
                      &dynamic_, b.islandOf.argument(), b.islandBodies.argument()};
    device_.launch(kernels_->islandScatterBodies, dynamic_, bodies);
    b.bigCount.upload(std::vector<int>(kColorSlots, 0));
    void* pairs[] = {b.list.argument(), &active, b.pairColor[b.current].argument(), b.slotOf[b.current].argument(), b.colored.argument(), b.islandOf.argument(),
                     &dynamic_, b.pairStartIsland.argument(), b.pairFill.argument(), b.islandPairs.argument(), b.inIsland.argument(), b.slotColor.argument(), b.bigCount.argument()};
    device_.launch(kernels_->islandScatterPairs, active, pairs);
    std::vector<int> total;
    b.islandTotal.download(total), b.bigCount.download(bigCount_);
    islands_ = total[0];
    if (islands_ > 0) packIslands();
}

// Пачки островов на варп (H128): острова подряд, пока пар не больше kWarpPairs и подвижных тел не больше kWarpBodies. Тела и
// места пар островов подряд лежат подряд — пачке нужны только начала и числа: списки в одном массиве batches. Остров крупнее
// пачки (жёсткое решение, Settings::rigidPairs) — пачка сам себе: пятый список — начало его рабочей памяти, у обычной пачки −1.
void CubeSystem::packIslands() {
    Buffers& b = *buffers_;
    std::vector<int> bodies, pairs, bodyStart, bodyCount, pairStart, pairCount, rowStart;
    b.bodyCount.download(bodies, size_t(islands_)), b.pairCountIsland.download(pairs, size_t(islands_));
    for (int j = 0, body = 0, pair = 0; j < islands_; body += bodies[size_t(j)], pair += pairs[size_t(j)], ++j) {
        if (pairCount.empty() || pairCount.back() + pairs[size_t(j)] > kWarpPairs || bodyCount.back() + bodies[size_t(j)] > kWarpBodies)
            bodyStart.push_back(body), bodyCount.push_back(0), pairStart.push_back(pair), pairCount.push_back(0);
        bodyCount.back() += bodies[size_t(j)], pairCount.back() += pairs[size_t(j)];
    }
    batches_ = int(pairCount.size());
    int rows = 0;
    for (int j = 0; j < batches_; ++j) {
        const bool large = pairCount[size_t(j)] > kWarpPairs || bodyCount[size_t(j)] > kWarpBodies;
        rowStart.push_back(large ? rows : -1), rows += large ? pairCount[size_t(j)] : 0;
    }
    if (rows > rigidMemory_) throw std::runtime_error("CubeSystem: пар в жёстких островах больше отведённой памяти (64 · rigidPairs)");
    std::vector<int> packed;
    for (const std::vector<int>* list : {&bodyStart, &bodyCount, &pairStart, &pairCount, &rowStart}) packed.insert(packed.end(), list->begin(), list->end());
    b.batches.upload(packed, packed.size());
}

// Малые острова — все подшаги и отскок разом, блок из одного варпа на пачку островов (cubeSolveIslands); остров крупнее пачки —
// тем же блоком в памяти карты.
void CubeSystem::solveIslands(const void* step, float h) {
    Buffers& b = *buffers_;
    IslandStepF k{*static_cast<const StepF*>(step), {settings_.gravity[0], settings_.gravity[1], settings_.gravity[2]}, h, settings_.damping, settings_.maxSpeed,
                  settings_.shockPropagation ? b.constants.touching : 0,
                  settings_.substeps, restitution_ ? settings_.restitutionIterations : 0, settings_.warmStart ? 1 : 0, settings_.relax ? 1 : 0,
                  settings_.islandColors ? 1 : 0, settings_.rigidPairs > 0 ? kRigidTurns : 0};
    struct {
        Address bodies, bodyStart, bodyCount, pairs, pairStart, pairCount, slotColor, pairOfSlot;
    } lists{b.islandBodies.address(), b.batches.address(), b.batches.address() + Address(batches_) * sizeof(int), b.islandPairs.address(),
            b.batches.address() + 2 * Address(batches_) * sizeof(int), b.batches.address() + 3 * Address(batches_) * sizeof(int), b.slotColor.address(),
            b.pairOfSlot.address()};
    struct {
        Address rows, marks, dv, dw, used, rowStart;
    } memory{b.rigidRows.address(), b.rigidMarks.address(), b.rigidDv.address(), b.rigidDw.address(), b.rigidUsed.address(),
             b.batches.address() + 4 * Address(batches_) * sizeof(int)};
    void* args[] = {&b.rigid, b.colored.argument(), b.coloredExtra.argument(), &lists, &k, &memory};
    device_.launch(kernels_->solveIslands, batches_ * 32, args, 32);
}

// Группы по цветам подряд: пар и групп каждого цвета читается процессором — по ним запускается решение цвета (нить на группу).
void CubeSystem::groupByColor(int active, int groups) {
    Buffers& b = *buffers_;
    b.colorCount.upload(std::vector<int>(2 * kColorSlots, 0)), b.colorFill.upload(std::vector<int>(2 * kColorSlots, 0));
    void* count[] = {&groups, &active, b.head->argument(), b.color.argument(), b.colorCount.argument()};
    device_.launch(kernels_->colorCount, groups, count);
    std::vector<int> counts;
    b.colorCount.download(counts);
    colorCount_.assign(counts.begin(), counts.begin() + kColorSlots), groupCount_.assign(counts.begin() + kColorSlots, counts.end());
    while (!colorCount_.empty() && colorCount_.back() == 0) colorCount_.pop_back();
    groupCount_.resize(colorCount_.size());
    colorStart_.assign(size_t(kColorSlots), 0), groupStart_.assign(size_t(kColorSlots), 0);
    for (size_t c = 1; c < colorCount_.size(); ++c) colorStart_[c] = colorStart_[c - 1] + colorCount_[c - 1], groupStart_[c] = groupStart_[c - 1] + groupCount_[c - 1];
    std::vector<int> starts = colorStart_;
    starts.insert(starts.end(), groupStart_.begin(), groupStart_.end());
    b.colorStart.upload(starts);
    if (colorCount_.size() > size_t(kOverflow)) { // места пар переполнения — по порядку номеров
        void* flags[] = {&groups, &active, b.head->argument(), b.color.argument(), b.chosen.argument()};
        device_.launch(kernels_->overflowFlags, groups, flags), scan(b.chosen.argument(), b.overflowRank.argument(), groups);
    }
    void* scatter[] = {b.list.argument(), &groups, &active, b.head->argument(), b.color.argument(), b.colorStart.argument(), b.colorFill.argument(),
                       b.overflowRank.argument(), b.slotOf[b.current].argument(), b.pairColor[b.current].argument(), b.groupSlots.argument(),
                       b.pairOfSlot.argument(), b.chain.argument()};
    device_.launch(kernels_->colorScatter, groups, scatter);
    int words = pairWords_, extraWords = extraWords_;
    void* copy[] = {b.list.argument(), &active, b.slotOf[b.current].argument(), b.found.argument(), b.colored.argument(), &words};
    device_.launch(kernels_->copyPairs, active * words, copy, 256);
    void* copyExtra[] = {b.list.argument(), &active, b.slotOf[b.current].argument(), b.foundExtra.argument(), b.coloredExtra.argument(), &extraWords};
    device_.launch(kernels_->copyPairs, active * extraWords, copyExtra, 256);
}

// Фаза phase по цветам больших островов, цвет за цветом: пары цвета разом (cubeSolvePairs, у процессора — пачками, CubeWide), затем
// группа принимает приращения своих пар (cubeSumGroups); step — постоянные подшага (StepF). У процессора все цвета с пачками идут
// одним запуском (CubeWide::solveColors) — ответ тот же, что у запуска на цвет: переполнение, единственный цвет без пачек, идёт
// последним и так и так; у составных тел после каждого цвета — суммы групп, поэтому там цвет за цветом.
void CubeSystem::solve(int phase, const void* step) {
    Buffers& b = *buffers_;
    const bool packed = wide_ && phase <= 2, together = packed && pieces_ == count_;
    if (together) wide_->solveColors(phase, step);
    for (size_t c = 0; c < colorCount_.size(); ++c) {
        int first = colorStart_[c], count = colorCount_[c], firstGroup = groupStart_[c], groups = groupCount_[c];
        if (bigCount_[c] == 0 || (together && wide_->has(c))) continue;
        void* pairs[] = {&b.rigid, b.colored.argument(), b.coloredExtra.argument(), b.inIsland.argument(), b.chain.argument(), b.change.argument(), &first, &count,
                         &phase, const_cast<void*>(step)};
        void* sums[] = {&b.rigid, b.colored.argument(), b.inIsland.argument(), b.groupSlots.argument(), b.change.argument(), &firstGroup, &groups, &phase};
        void* overflow[] = {&b.rigid, b.colored.argument(), b.coloredExtra.argument(), b.inIsland.argument(), &first, &count, &phase, const_cast<void*>(step)};
        if (c == size_t(kOverflow)) device_.launch(kernels_->solveOverflow, 1, overflow, 1);
        else if (!(packed && wide_->solve(c, first, count, phase, step)))
            device_.launch(kernels_->solvePairs, count, pairs);
        if (c != size_t(kOverflow) && pieces_ != count_) device_.launch(kernels_->sumGroups, groups, sums); // у простых тел групп нет
    }
}

// Подшаги мягкого шага Box3D: скорости, тёплый старт, толкание, позиции, расслабление; после них — отскок. Малые острова решаются
// своим ядром целиком (solveIslands), проходы по карте — только для больших и для сочленений (CubeJoints). Частоты контакта f (пары подвижных тел) и f₀ (с
// неподвижным телом, затухание половинное) вместе не выше f + 1,5 f₀ ≤ 1 / (2 h): за этой границей покоящиеся тела дрожат (Т22);
// лишнее снимается с обеих в одно число раз. При f₀ = 2 f это предел Box3D «f не выше восьмой доли частоты подшагов» (physics_world.c).
void CubeSystem::substeps(float dt) {
    Buffers& b = *buffers_;
    float h = dt / float(settings_.substeps);
    const float limit = 0.125f / h, load = (settings_.contactHertz + 1.5f * settings_.staticHertz) / 4;
    const float hertz = load > limit ? limit * (settings_.contactHertz / load) : settings_.contactHertz;
    const float staticHertz = load > limit ? limit * (settings_.staticHertz / load) : settings_.staticHertz;
    const StepF step{1 / h, settings_.contactSpeed, settings_.restitutionThreshold, softness(hertz, settings_.dampingRatio, h),
                     softness(staticHertz, settings_.dampingRatio / 2, h)};
    Float3 gravity{settings_.gravity[0], settings_.gravity[1], settings_.gravity[2]};
    void* velocities[] = {&b.rigid, b.islandOf.argument(), &gravity, &h, &settings_.damping, &settings_.maxSpeed};
    void* positions[] = {&b.rigid, b.islandOf.argument(), &h};
    const struct {
        SoftnessF soft;
        float h;
    } joint{softness(std::min(settings_.jointHertz, 0.25f / h), settings_.jointDampingRatio, h), h}; // JointStep ядра
    // Сочленения — перед контактами: последнее слово у контактов, тела не входят друг в друга. На нечётном подшаге цвета
    // сочленений идут с конца: первое в обходе сочленение тела берёт больше нагрузки, и при одном порядке перекос копится —
    // машинку на четырёх шарнирах уводило вбок на 6 мм за метр, с чередованием — на 1 (опыт sweep_order, 100 машинок).
    bool backward = false;
    const auto pass = [&](int phase) {
        if (joints_) joints_->solve(&b.rigid, phase, &joint, backward);
        solve(phase, &step);
    };
    if (islands_ > 0) solveIslands(&step, h);
    if (wide_) wide_->prepare(colorStart_, colorCount_, bigCount_, kOverflow, &step);
    for (int s = 0; s < settings_.substeps; ++s) {
        backward = s % 2 == 1;
        bodies_->push(h);
        device_.launch(kernels_->integrateVelocities, dynamic_, velocities);
        if (settings_.warmStart) pass(0);
        pass(1);
        device_.launch(kernels_->integratePositions, dynamic_, positions);
        if (wide_) wide_->posesMoved();
        if (settings_.relax) pass(2);
    }
    if (wide_) wide_->keep();
    for (int k = 0; restitution_ && k < settings_.restitutionIterations; ++k) solve(3, &step);
}

// Площадки пар (cubeManifolds). Ядру — адреса прошлого кадра (PreviousFrame) и выходов этого (PairOutput), как в CubeKernels.cu.
void CubeSystem::findPatches(float dt, int previous) {
    Buffers& b = *buffers_;
    struct {
        Address patches, solved, solvedExtra, slotOf, first, count, color;
    } before{b.patches[previous].address(), b.colored.address(), b.coloredExtra.address(), b.slotOf[previous].address(), b.firstPair[previous].address(),
             b.pairCount[previous].address(), b.pairColor[previous].address()};
    struct {
        Address found, foundExtra, patches, active, slotOf, inherited, deepest;
    } out{b.found.address(), b.foundExtra.address(), b.patches[b.current].address(), b.active.address(), b.slotOf[b.current].address(), b.inherited.address(), b.deepest.address()};
    void* args[] = {&b.rigid, &b.hullArrays, &b.constants, b.pairs.argument(), b.pairStart.argument(), b.pairsOf.argument(), &capacity_, &dt, &before, &out,
                    b.reused.argument()};
    device_.launch(kernels_->manifolds, capacity_, args);
}

// Кадр: начало кадра тел и бруски кусков, ячейка сетки по ним, сетка, пары, площадки, раскраска, подшаги, поза конца кадра и позы кусков.
// Перед ним — правки тел, сделанные снаружи: силы уходят на карту, а куски тел, чью позу меняли, встают на новые места.
void CubeSystem::step(float dt, const std::function<void(Stage)>& after) {
    const auto mark = [&](Stage stage) { if (after) after(stage); };
    Buffers& b = *buffers_;
    void* bodies[] = {&b.rigid};
    void* pieces[] = {&b.rigid, &b.constants, &dt, b.reach.argument()};
    if (bodies_->begin()) device_.launch(kernels_->placePieces, pieces_, bodies);
    b.reach.upload({0u, 0u});
    device_.launch(kernels_->frameStart, count_, bodies), device_.launch(kernels_->pieceExtent, pieces_, pieces);
    fitGrid(), sortByCell(), ++frame_;
    // Кадр без живых пар после такого же повторяет его: пары, точки, цвета и острова — прежние, пересчёт дал бы те же числа.
    const bool live = countPairs(), fresh = live || !still_;
    if (fresh) b.current = 1 - b.current, writePairs();
    mark(Stage::Pairs);
    if (fresh) findPatches(dt, 1 - b.current);
    mark(Stage::Manifolds);
    if (fresh) touching_ = compact(), color(touching_);
    mark(Stage::Coloring);
    still_ = !live, repeated_ += !fresh;
    substeps(dt);
    device_.launch(kernels_->frameEnd, dynamic_, bodies), device_.launch(kernels_->placePieces, pieces_, bodies);
    if (sleep_) sleep_->count(&b.rigid, dt);
    bodies_->end();
    mark(Stage::Solve);
}

void CubeSystem::setDrive(int joint, bool holdSpeed, float driveSpeed, float driveStrength) {
    if (!joints_) throw std::runtime_error("CubeSystem: в сцене нет сочленений");
    joints_->setDrive(joint, holdSpeed, driveSpeed, driveStrength);
}

void CubeSystem::poses(std::vector<float>& position, std::vector<float>& orientation) const {
    buffers_->piecePosition.download(position), buffers_->pieceOrientation.download(orientation);
}

std::vector<float> CubeSystem::halfExtents() const {
    std::vector<float> half;
    buffers_->halfExtent.download(half);
    return half;
}

std::vector<CubeSystem::State> CubeSystem::states() const { return bodies_->states(); }

// Кадры, повторившие прошлый (step), — в счёт отчёта, как если бы их пересчитали.
void CubeSystem::countRepeats() {
    Buffers& b = *buffers_;
    void* repeats[] = {b.colored.argument(), &touching_, &repeated_, b.deepest.argument(), b.reused.argument()};
    if (repeated_ > 0) device_.launch(kernels_->repeatDepths, touching_, repeats);
    repeated_ = 0;
}

CubeSystem::Report CubeSystem::report() {
    Buffers& b = *buffers_;
    countRepeats();
    b.broken.upload({0});
    void* args[] = {&b.rigid, b.broken.argument()};
    device_.launch(kernels_->broken, dynamic_, args);
    std::vector<unsigned> bits;
    std::vector<int> broken, starts, counts, reused;
    std::vector<float> state;
    b.deepest.download(bits), b.broken.download(broken), b.pairStart.download(starts), b.pairsOf.download(counts), b.state.download(state);
    b.reused.download(reused);
    b.deepest.upload({0u, 0u}), b.reused.upload(std::vector<int>(kReusedInts, 0));
    Report report{};
    std::memcpy(&report.deepest, bits.data(), sizeof(float));
    report.deepPoints = int(bits[1]);
    report.pairs = starts.back() + counts.back(), report.touching = touching_, report.colors = std::min(int(colorCount_.size()), kMaxColors), report.capacity = capacity_;
    report.overflowPairs = colorCount_.size() > size_t(kOverflow) ? colorCount_[size_t(kOverflow)] : 0;
    report.broken = broken[0], report.reused = reusedOf(reused), report.overflowFrames = reused[1], report.peakPairs = std::max(reused[2], report.pairs), report.colorSizes = colorCount_;
    std::vector<int> pairs, active;
    b.pairs.download(pairs), b.active.download(active);
    report.islandPairs = islandsOf(pairs, bodyOf_, active, std::min(report.pairs, capacity_), dynamic_), report.smallIslands = islands_;
    report.asleep = sleep_ ? sleep_->sleepers() : 0;
    report.busiest = busiestOf(pairs, bodyOf_, active, std::min(report.pairs, capacity_), dynamic_);
    std::vector<int> slots; // начало и число пар каждой группы, по цветам; пары переполнения — одна цепочка
    const size_t colors = colorCount_.size();
    if (colors > 0) b.groupSlots.download(slots, 2 * size_t(groupStart_[colors - 1] + groupCount_[colors - 1]));
    for (size_t c = 0; c < colors; ++c) {
        int longest = c == size_t(kOverflow) ? colorCount_[c] : 0;
        for (int g = groupStart_[c]; c != size_t(kOverflow) && g < groupStart_[c] + groupCount_[c]; ++g) longest = std::max(longest, slots[size_t(2 * g + 1)]);
        report.chain += longest;
    }
    double speed = 0;
    for (int i = 0; i < dynamic_; ++i) {
        const float* v = &state[size_t(kStateFloats * i)]; // скорость — первые три числа записи
        speed += std::sqrt(double(v[0]) * v[0] + double(v[1]) * v[1] + double(v[2]) * v[2]);
    }
    report.meanSpeed = float(speed / dynamic_);
    return report;
}

} // namespace kp::gpu
