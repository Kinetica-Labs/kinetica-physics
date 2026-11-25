#include "CubeSystem.h"

#include "FloatData.h"
#include "ShapeTable.h"
#include "kernels/Cubes.h"

#include <collision/ContactPair.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <stdexcept>

extern const char kKernelsFloatPtx[];

namespace kp::gpu {
namespace {

constexpr int kScanBlock = 1024; // как в Kernels.cu
constexpr int kMaxRounds = 255;  // раундов раскраски: на номер раунда в ключе заявки восемь бит
constexpr int kMaxColors = 64;   // цветов: маска занятых цветов тела — 64 бита
constexpr int kRoundBatch = 8;   // раундов между проверками, все ли пары окрашены
constexpr float kTwoPi = 6.28318530717958647f;
constexpr int kStateFloats = 20;  // SolverState модуля float (kernels/Cubes.h): три вектора, кватернион, масса, шесть чисел инерции

struct Float3 {
    float x, y, z;
};
// Зеркала структур модуля float: CubeConstants (kernels/Cubes.h) и Softness (CubeKernels.cu); раскладку сверяет cubeLayout.
struct ConstantsF {
    Float3 lower;
    float cell;
    int nx, ny, nz;
    float radius, maxMargin, speculative, friction, touching, boundary, recycle;
    int carry;
};
struct SoftnessF {
    float biasRate, massScale, impulseScale;
};

// Сцена на CPU простыми массивами во float — то, что уходит на карту: кубы, затем пол и четыре стенки ящика —
// неподвижные бруски толщиной 0,5 м.
struct HostScene {
    std::vector<float> position, orientation, inverseMass, inverseInertia, halfExtent;
    ShapeTable table;
    int dynamic = 0;

    void add(const Body& body, Vector3 half) {
        for (Real v : {body.position.x, body.position.y, body.position.z}) position.push_back(float(v));
        orientation.insert(orientation.end(), {1, 0, 0, 0});
        inverseMass.push_back(float(body.mass.inverseMass));
        for (Real v : {body.mass.inverseInertia.x, body.mass.inverseInertia.y, body.mass.inverseInertia.z}) inverseInertia.push_back(float(v));
        for (Real v : {half.x, half.y, half.z}) halfExtent.push_back(float(v));
    }
};

HostScene hostScene(const std::vector<float>& positions, const CubeSystem::Settings& s) {
    HostScene scene;
    std::vector<Body> bodies;
    const auto add = [&](const Body& body, Vector3 half) { scene.add(body, half), bodies.push_back(body); };
    const Real h = s.halfExtent, wall = Real(0.25);
    for (size_t i = 0; i + 2 < positions.size(); i += 3) add(Body::box({h, h, h}, s.density, {positions[i], positions[i + 1], positions[i + 2]}), {h, h, h});
    scene.dynamic = int(bodies.size());
    const Vector3 low{s.boxLow[0], s.boxLow[1], s.boxLow[2]}, high{s.boxHigh[0], s.boxHigh[1], s.boxHigh[2]};
    const Vector3 half = Real(0.5) * (high - low), centre = Real(0.5) * (high + low);
    const auto fixed = [&](Vector3 extent, Vector3 at) { add(Body::box(extent, 0, at), extent); };
    fixed({half.x + 2 * wall, wall, half.z + 2 * wall}, {centre.x, low.y - wall, centre.z});
    fixed({wall, half.y, half.z}, {high.x + wall, centre.y, centre.z}), fixed({wall, half.y, half.z}, {low.x - wall, centre.y, centre.z});
    fixed({half.x, half.y, wall}, {centre.x, centre.y, high.z + wall}), fixed({half.x, half.y, wall}, {centre.x, centre.y, low.z - wall});
    scene.table = ShapeTable::of(bodies);
    return scene;
}

// Постоянные кадра: ячейка — два охватывающих радиуса и наибольший запас (половина ребра), тогда пары — только соседние ячейки.
ConstantsF constantsOf(const CubeSystem::Settings& s) {
    const float radius = s.halfExtent * std::sqrt(3.0f), maxMargin = s.halfExtent, cell = 2 * radius + maxMargin;
    const auto cellsAlong = [&](int a) { return int(std::ceil((s.boxHigh[a] - s.boxLow[a]) / cell)); };
    return {{s.boxLow[0], s.boxLow[1], s.boxLow[2]}, cell, cellsAlong(0), cellsAlong(1), cellsAlong(2), radius, maxMargin, s.speculative, s.friction,
            float(kContactDistance), float(kOnBoundary), s.recycleDistance, s.carryImpulses ? 1 : 0};
}

} // namespace

struct CubeSystem::Kernels {
    Function frameStart, gridClear, gridCount, scanBlocks, scanSums, addOffsets, gridScatter, gridSortRanges, pairCount, pairWrite, manifolds,
        integrateVelocities, integratePositions, frameEnd, compact, uncolor, clearClaims, claim, takeColor, colorCount, colorScatter, copyPairs, solvePairs, broken;
    explicit Kernels(const Device& d)
        : frameStart(d.function("cubeFrameStart")), gridClear(d.function("gridClear")), gridCount(d.function("gridCount")),
          scanBlocks(d.function("gridScanBlocks")), scanSums(d.function("gridScanSums")), addOffsets(d.function("gridAddOffsets")),
          gridScatter(d.function("gridScatter")), gridSortRanges(d.function("gridSortRanges")), pairCount(d.function("cubePairCount")),
          pairWrite(d.function("cubePairWrite")), manifolds(d.function("cubeManifolds")),
          integrateVelocities(d.function("cubeIntegrateVelocities")),
          integratePositions(d.function("cubeIntegratePositions")), frameEnd(d.function("cubeFrameEnd")),  compact(d.function("cubeCompact")), uncolor(d.function("cubeUncolor")), clearClaims(d.function("cubeClearClaims")),
          claim(d.function("cubeClaim")), takeColor(d.function("cubeTakeColor")), colorCount(d.function("cubeColorCount")),
          colorScatter(d.function("cubeColorScatter")), copyPairs(d.function("cubeCopyPairs")), solvePairs(d.function("cubeSolvePairs")), broken(d.function("cubeBroken")) {}
};

// Массивы на карте. Тела и формы — из сцены; сетка — по ячейкам; пары — по ёмкости capacity, пара решателя — pairBytes.
struct CubeSystem::Buffers {
    DeviceArray<float> position, orientation, state, inverseMass, inverseInertia, halfExtent, extent;
    DeviceArray<int> shapeOf;
    DeviceArray<ShapeDataF> shapes;
    DeviceArray<HullRecord> hulls;
    DeviceArray<float> vertices;
    DeviceArray<HullFaceF> faces;
    DeviceArray<int> loops;
    DeviceArray<HullEdge> edges;
    DeviceArray<int> cellCount, fill, start, cellOf, order, pairsOf, pairStart, blockSums, pairs;
    DeviceArray<std::uint8_t> found;              // пары решателя по номерам пар
    DeviceArray<std::uint8_t> colored;            // они же подряд по цветам
    DeviceArray<std::uint8_t> patches[2];         // площадки пар в осях их тел по номерам пар — этого и прошлого кадра
    DeviceArray<int> slotOf[2];                   // место пары по номеру в colored этого и прошлого кадра; −1 — пара без точек
    DeviceArray<int> firstPair[2], pairCount[2];  // номера пар каждого тела
    int current = 0;
    DeviceArray<int> active, activeStart, list, color, chosen, total, uncolored, reused, colorCount, colorStart, colorFill;
    DeviceArray<unsigned long long> claim, used; // заявки тел в раунде раскраски и маски их занятых цветов
    DeviceArray<unsigned> deepest;
    DeviceArray<int> broken;
    RigidArrays rigid;
    HullArrays hullArrays;
    ConstantsF constants;

    Buffers(const Device& d, const HostScene& s, const ConstantsF& k, int capacity, int pairBytes, int patchBytes)
        : position(d, s.position.size()), orientation(d, s.orientation.size()), state(d, kStateFloats * s.inverseMass.size()), inverseMass(d, s.inverseMass.size()),
          inverseInertia(d, s.inverseInertia.size()), halfExtent(d, s.halfExtent.size()), extent(d, s.halfExtent.size()), shapeOf(d, s.table.shapeOf.size()), shapes(d, s.table.shapes.size()),
          hulls(d, s.table.hulls.size()), vertices(d, 3 * s.table.vertices.size()), faces(d, s.table.faces.size()), loops(d, s.table.loops.size()),
          edges(d, s.table.edges.size()), cellCount(d, size_t(k.nx * k.ny * k.nz)), fill(d, cellCount.bytes() / sizeof(int)), start(d, fill.bytes() / sizeof(int)),
          cellOf(d, size_t(s.dynamic)), order(d, size_t(s.dynamic)), pairsOf(d, size_t(s.dynamic)), pairStart(d, size_t(s.dynamic)),
          blockSums(d, std::max({start.bytes(), pairStart.bytes(), size_t(capacity) * sizeof(int)}) / sizeof(int) / kScanBlock + 1),
          pairs(d, 2 * size_t(capacity)),
          found(d, size_t(capacity) * size_t(pairBytes)), colored(d, size_t(capacity) * size_t(pairBytes)),
          patches{{d, size_t(capacity) * size_t(patchBytes)}, {d, size_t(capacity) * size_t(patchBytes)}},
          slotOf{{d, size_t(capacity)}, {d, size_t(capacity)}}, firstPair{{d, size_t(s.dynamic)}, {d, size_t(s.dynamic)}},
          pairCount{{d, size_t(s.dynamic)}, {d, size_t(s.dynamic)}}, active(d, size_t(capacity)), activeStart(d, size_t(capacity)),
          list(d, size_t(capacity)), color(d, size_t(capacity)), chosen(d, size_t(capacity)), total(d, 1), uncolored(d, 1), reused(d, 1),
          colorCount(d, kMaxColors), colorStart(d, kMaxColors), colorFill(d, kMaxColors), claim(d, size_t(s.dynamic)), used(d, size_t(s.dynamic)), deepest(d, 1), broken(d, 1),
          rigid{position.pointer<Vector3>(), orientation.pointer<Quaternion>(), state.pointer<SolverState>(), inverseMass.pointer<Real>(),
                inverseInertia.pointer<Vector3>(), halfExtent.pointer<Vector3>(), extent.pointer<Vector3>(), shapeOf.pointer(),
                s.dynamic, int(s.inverseMass.size())},
          hullArrays{shapes.pointer<ShapeData>(), hulls.pointer(), vertices.pointer<Vector3>(), faces.pointer<HullFace>(), loops.pointer(), edges.pointer()},
          constants(k) {
        position.upload(s.position), orientation.upload(s.orientation), inverseMass.upload(s.inverseMass), inverseInertia.upload(s.inverseInertia);
        halfExtent.upload(s.halfExtent), shapeOf.upload(s.table.shapeOf), shapes.upload(narrowShapes(s.table.shapes)), hulls.upload(s.table.hulls);
        vertices.upload(narrow(s.table.vertices, 3)), faces.upload(narrowFaces(s.table.faces)), loops.upload(s.table.loops), edges.upload(s.table.edges);
        state.upload(std::vector<float>(kStateFloats * s.inverseMass.size(), 0.0f));
        deepest.upload({0u}), reused.upload({0});
        for (DeviceArray<int>* empty : {&pairCount[0], &pairCount[1], &firstPair[0], &firstPair[1]}) empty->upload(std::vector<int>(size_t(s.dynamic), 0));
    }

};

CubeSystem::CubeSystem(const std::vector<float>& positions, const Settings& settings)
    : device_(kKernelsFloatPtx), settings_(settings), kernels_(std::make_unique<Kernels>(device_)) {
    const HostScene scene = hostScene(positions, settings);
    if (scene.dynamic == 0) throw std::runtime_error("CubeSystem: кубов нет");
    const ConstantsF constants = constantsOf(settings);
    DeviceArray<int> sizes(device_, 4);
    void* layout[] = {sizes.argument()};
    device_.launch(device_.function("cubeLayout"), 1, layout), device_.synchronize();
    std::vector<int> got;
    sizes.download(got);
    if (got[1] != int(sizeof(ConstantsF)) || got[2] != kStateFloats * int(sizeof(float))) throw std::runtime_error("CubeSystem: раскладка модуля float не та");
    dynamic_ = scene.dynamic, count_ = int(scene.inverseMass.size()), capacity_ = settings.pairsPerBody * dynamic_;
    cells_ = constants.nx * constants.ny * constants.nz;
    pairWords_ = got[0] / int(sizeof(unsigned));
    buffers_ = std::make_unique<Buffers>(device_, scene, constants, capacity_, got[0], got[3]);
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

// Порядок тел по ячейкам: счёт, начала, раздача мест, порядок в ячейке — по номеру тела.
void CubeSystem::sortByCell() {
    Buffers& b = *buffers_;
    ConstantsF& k = b.constants;
    void* clear[] = {b.cellCount.argument(), b.fill.argument(), &cells_};
    device_.launch(kernels_->gridClear, cells_, clear, 256);
    void* count[] = {b.position.argument(), &dynamic_, &k.lower, &k.cell, &k.nx, &k.ny, &k.nz, b.cellCount.argument(), b.cellOf.argument()};
    device_.launch(kernels_->gridCount, dynamic_, count, 256);
    scan(b.cellCount.argument(), b.start.argument(), cells_);
    void* scatter[] = {b.cellOf.argument(), b.start.argument(), b.fill.argument(), b.order.argument(), &dynamic_};
    device_.launch(kernels_->gridScatter, dynamic_, scatter, 256);
    void* sort[] = {b.start.argument(), b.cellCount.argument(), b.order.argument(), &cells_};
    device_.launch(kernels_->gridSortRanges, cells_, sort, 256);
}

// Пары: число у каждого тела, места префиксной суммой, запись.
void CubeSystem::findPairs() {
    Buffers& b = *buffers_;
    void* count[] = {&b.rigid, &b.constants, b.start.argument(), b.cellCount.argument(), b.order.argument(), b.pairsOf.argument()};
    device_.launch(kernels_->pairCount, dynamic_, count);
    scan(b.pairsOf.argument(), b.pairStart.argument(), dynamic_);
    void* write[] = {&b.rigid, &b.constants, b.start.argument(), b.cellCount.argument(), b.order.argument(), b.pairStart.argument(), &capacity_, b.pairs.argument(),
                     b.firstPair[b.current].argument(), b.pairCount[b.current].argument()};
    device_.launch(kernels_->pairWrite, dynamic_, write);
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

// Раскраска пар с точками раундами (cubeClaim, cubeTakeColor), пачками по kRoundBatch, пока не окрашены все.
void CubeSystem::color(int active) {
    Buffers& b = *buffers_;
    colorCount_.clear();
    if (active == 0) return;
    void* clear[] = {b.claim.argument(), b.used.argument(), &dynamic_};
    device_.launch(kernels_->clearClaims, dynamic_, clear);
    void* uncolor[] = {b.color.argument(), &active};
    device_.launch(kernels_->uncolor, active, uncolor);
    int rounds = 0;
    for (int remaining = active; remaining > 0;) {
        if (rounds + kRoundBatch > kMaxRounds) throw std::runtime_error("CubeSystem: пары не окрашены за 255 раундов");
        for (int r = 0; r < kRoundBatch; ++r, ++rounds) {
            if (r == kRoundBatch - 1) b.uncolored.upload({0});
            void* claim[] = {b.list.argument(), &active, b.color.argument(), b.found.argument(), &dynamic_, &rounds, b.claim.argument(), b.used.argument(),
                             b.chosen.argument()};
            device_.launch(kernels_->claim, active, claim);
            void* take[] = {b.list.argument(), &active, b.color.argument(), b.found.argument(), &dynamic_, &rounds, b.claim.argument(), b.used.argument(),
                            b.chosen.argument(), b.uncolored.argument()};
            device_.launch(kernels_->takeColor, active, take);
        }
        std::vector<int> left;
        b.uncolored.download(left);
        remaining = left[0];
    }
    groupByColor(active);
}

// Пары по цветам подряд: счёт каждого цвета читается процессором — по нему запускается решение цвета.
void CubeSystem::groupByColor(int active) {
    Buffers& b = *buffers_;
    b.colorCount.upload(std::vector<int>(kMaxColors, 0)), b.colorFill.upload(std::vector<int>(kMaxColors, 0));
    void* count[] = {&active, b.color.argument(), b.colorCount.argument()};
    device_.launch(kernels_->colorCount, active, count);
    b.colorCount.download(colorCount_);
    while (!colorCount_.empty() && colorCount_.back() == 0) colorCount_.pop_back();
    colorStart_.assign(size_t(kMaxColors), 0);
    for (size_t c = 1; c < colorCount_.size(); ++c) colorStart_[c] = colorStart_[c - 1] + colorCount_[c - 1];
    b.colorStart.upload(colorStart_);
    void* scatter[] = {b.list.argument(), &active, b.color.argument(), b.colorStart.argument(), b.colorFill.argument(), b.slotOf[b.current].argument()};
    device_.launch(kernels_->colorScatter, active, scatter);
    int words = pairWords_;
    void* copy[] = {b.list.argument(), &active, b.slotOf[b.current].argument(), b.found.argument(), b.colored.argument(), &words};
    device_.launch(kernels_->copyPairs, active * words, copy, 256);
}

// Фаза подшага по цветам, цвет за цветом. Мягкость контакта — Box3D b3MakeSoft, частота не выше четверти частоты подшагов.
void CubeSystem::solve(int phase, float h) {
    Buffers& b = *buffers_;
    const float hertz = std::min(settings_.contactHertz, 0.25f / h), omega = kTwoPi * hertz;
    const float a1 = 2 * settings_.dampingRatio + h * omega, a2 = h * omega * a1, a3 = 1 / (1 + a2);
    SoftnessF soft{omega / a1, a2 * a3, a3};
    float inverseH = 1 / h;
    for (size_t c = 0; c < colorCount_.size(); ++c) {
        int first = colorStart_[c], count = colorCount_[c];
        if (count == 0) continue;
        void* args[] = {&b.rigid, b.colored.argument(), &first, &count, &phase, &inverseH, &soft, &settings_.maxPush};
        device_.launch(kernels_->solvePairs, count, args);
    }
}

// Площадки пар (cubeManifolds). Ядру — адреса прошлого кадра (PreviousFrame) и выходов этого (PairOutput), как в CubeKernels.cu.
void CubeSystem::findPatches(float dt, int previous) {
    Buffers& b = *buffers_;
    struct {
        Address patches, solved, slotOf, first, count;
    } before{b.patches[previous].address(), b.colored.address(), b.slotOf[previous].address(), b.firstPair[previous].address(),
             b.pairCount[previous].address()};
    struct {
        Address found, patches, active, slotOf, deepest;
    } out{b.found.address(), b.patches[b.current].address(), b.active.address(), b.slotOf[b.current].address(), b.deepest.address()};
    void* args[] = {&b.rigid, &b.hullArrays, &b.constants, b.pairs.argument(), b.pairStart.argument(), b.pairsOf.argument(), &capacity_, &dt, &before, &out,
                    b.reused.argument()};
    device_.launch(kernels_->manifolds, capacity_, args);
}

// Кадр (Box3D, мягкий шаг): поза начала кадра, сетка, пары, точки, раскраска; на каждом подшаге — скорости, тёплый
// старт, решение со сдвигом, позиции, расслабление.
void CubeSystem::step(float dt, const std::function<void(Stage)>& after) {
    const auto mark = [&](Stage stage) { if (after) after(stage); };
    Buffers& b = *buffers_;
    void* frame[] = {&b.rigid, &b.constants, &dt};
    device_.launch(kernels_->frameStart, count_, frame);
    const int previous = b.current;
    b.current = 1 - b.current;
    sortByCell(), findPairs(), mark(Stage::Pairs);
    findPatches(dt, previous);
    mark(Stage::Manifolds);
    touching_ = compact();
    color(touching_), mark(Stage::Coloring);
    float h = dt / float(settings_.substeps);
    Float3 gravity{settings_.gravity[0], settings_.gravity[1], settings_.gravity[2]};
    void* velocities[] = {&b.rigid, &gravity, &h, &settings_.damping};
    void* positions[] = {&b.rigid, &h};
    for (int s = 0; s < settings_.substeps; ++s) {
        device_.launch(kernels_->integrateVelocities, dynamic_, velocities);
        if (settings_.warmStart) solve(0, h);
        solve(1, h);
        device_.launch(kernels_->integratePositions, dynamic_, positions);
        if (settings_.relax) solve(2, h);
    }
    device_.launch(kernels_->frameEnd, dynamic_, frame);
    mark(Stage::Solve);
}

std::vector<float> CubeSystem::positions() const {
    std::vector<float> all;
    buffers_->position.download(all);
    all.resize(size_t(3 * dynamic_));
    return all;
}

CubeSystem::Report CubeSystem::report() {
    Buffers& b = *buffers_;
    b.broken.upload({0});
    void* args[] = {&b.rigid, b.broken.argument()};
    device_.launch(kernels_->broken, dynamic_, args);
    std::vector<unsigned> bits;
    std::vector<int> broken, starts, counts, reused;
    std::vector<float> state;
    b.deepest.download(bits), b.broken.download(broken), b.pairStart.download(starts), b.pairsOf.download(counts), b.state.download(state);
    b.reused.download(reused);
    b.deepest.upload({0u}), b.reused.upload({0});
    Report report{};
    std::memcpy(&report.deepest, bits.data(), sizeof(float));
    report.pairs = starts.back() + counts.back(), report.touching = touching_, report.colors = int(colorCount_.size()), report.capacity = capacity_;
    report.broken = broken[0], report.reused = reused[0];
    double speed = 0;
    for (int i = 0; i < dynamic_; ++i) {
        const float* v = &state[size_t(kStateFloats * i)]; // скорость — первые три числа записи
        speed += std::sqrt(double(v[0]) * v[0] + double(v[1]) * v[1] + double(v[2]) * v[2]);
    }
    report.meanSpeed = float(speed / dynamic_);
    return report;
}

} // namespace kp::gpu
