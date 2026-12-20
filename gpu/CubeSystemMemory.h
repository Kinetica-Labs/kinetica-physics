#pragma once
// Общее для файлов кадра массового режима (CubeSystem*.cpp): постоянные и зеркала записей модуля float — те же числа, что в
// ядрах (kernels/Cube*.cu; раскладку сверяет cubeLayout), ядра по именам и массивы на карте, разложенные по шагам кадра.

#include "CubeSystem.h"
#include "FloatData.h"
#include "kernels/Cubes.h"

#include <cstddef>
#include <cstdint>

namespace kp::gpu {

constexpr int kScanBlock = 1024; // как в Kernels.cu
constexpr int kMaxRounds = 255;  // раундов раскраски: на номер раунда в ключе заявки восемь бит; этот номер — «остаток в переполнение» (CubeColors.cu)
constexpr int kMaxColors = 64;   // цветов: маска занятых цветов тела — 64 бита
constexpr int kOverflow = 64;    // цвет переполнения (CubeColors.cu): его пары решает одна нить по очереди
constexpr int kFoundPairs = 16;  // соседей куска, запоминаемых счётом пар (CubeBroadPhase.cu)
constexpr int kColorSlots = kMaxColors + 1;
constexpr int kRoundBatch = 8;   // раундов между проверками, все ли пары окрашены
constexpr int kWarpPairs = 32, kWarpBodies = 64; // пачка островов на варп: пар и подвижных тел не больше (как в CubeIslandSolver.cu)
constexpr int kRigidTurns = 256;                 // шагов жёсткого решения нормалей острова на подшаг — не больше
constexpr int kRowFloats = 40;                   // чисел на пару в жёстком решении — наибольшее kRow (CubeIslandSolver.cu, у процессора)
constexpr int kStripes = 64, kStripe = 16;       // счётчик площадок без поиска — по полосам (как в CubeManifolds.cu)
constexpr int kReusedInts = kStripe * (kStripes + 1); // первая строка — общее число, дальше полосы
constexpr int kChangeFloats = 19;                // чисел в PairChange (CubeSubstep.h)

struct Float3 {
    float x, y, z;
};
// Зеркала структур модуля float: CubeConstants (kernels/Cubes.h), Softness и SolverStep (CubeSubstep.h), IslandStep
// (CubeIslandSolver.cu).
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
// Подшаги малого острова.
struct IslandStepF {
    StepF step;
    Float3 gravity;
    float h, damping, maxSpeed, supportBand;
    int substeps, restitutionIterations, warmStart, relax, recolor, rigidTurns;
};

struct HostScene; // сцена на процессоре простыми массивами (CubeSystem.cpp)

// Ядра кадра по именам.
struct CubeSystem::Kernels {
    Function frameStart, placePieces, pieceExtent, groupStarts, groupLeaders, gridClear, gridCount, scanBlocks, scanSums, addOffsets, gridScatter, gridSortRanges, cellRecords, pairCount, pairWrite, sortPairs, manifolds, repeatDepths,
        integrateVelocities, integratePositions, frameEnd, compact, inherit, clearClaims, claim, takeColor, colorCount, colorScatter, overflowFlags, copyPairs,
        solvePairs, sumGroups, solveOverflow, impacts, broken,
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
          impacts(d.function("cubeImpacts")), broken(d.function("cubeBroken")),
          islandReset(d.function("cubeIslandReset")), islandUnite(d.function("cubeIslandUnite")), islandBodies(d.function("cubeIslandBodies")),
          islandPairs(d.function("cubeIslandPairs")), islandSmall(d.function("cubeIslandSmall")), islandSizes(d.function("cubeIslandSizes")),
          islandScatterBodies(d.function("cubeIslandScatterBodies")), islandScatterPairs(d.function("cubeIslandScatterPairs")),
          solveIslands(d.function("cubeSolveIslands")) {}
};

// Массивы на карте по шагам кадра. Каждая группа отводит свои при создании (конструктор — в файле своего шага), а места пар
// растит grow, когда пар кадра больше мест: числа, цвета и импульсы прошлого кадра сохраняются.
struct CubeSystem::Buffers {
    // Сцена: тела, куски и формы — из сцены процессора (CubeSystem.cpp). Позы и скорости дальше ведут кадр и правки тел.
    struct Scene {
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
        Scene(const Device& d, const HostScene& s);
    };
    // Шаг 1 — пары кусков (CubeSystemBroadPhase.cpp): сетка по ячейкам и пары по номерам.
    struct Broad {
        DeviceArray<int> cellCount, fill, start, cellOf, order;
        DeviceArray<float> cellRecords; // подвижные куски в порядке ячеек: центр, брусок, номера куска и тела (CellRecord, 8 слов)
        DeviceArray<unsigned> reach;    // наибольший брусок подвижных кусков и он же без пути за кадр, биты float (cubePieceExtent)
        DeviceArray<int> pairsOf, pairStart, pairs;
        DeviceArray<int> neighbours;    // соседи кусков, найденные счётом пар, — по kFoundPairs на кусок (запись пар их не ищет заново)
        DeviceArray<int> firstPair[2], pairCount[2]; // номера пар каждого тела — этого и прошлого кадра
        DeviceArray<int> live;          // номер кадра, в котором нашлась живая пара (cubePairCount)
        Broad(const Device& d, const ConstantsF& k, int dynamicPieces, int capacity);
        void grow(size_t capacity);
    };
    // Шаг 2 — площадки (CubeSystemManifolds.cpp): пары решателя по номерам пар.
    struct Contacts {
        DeviceArray<std::uint8_t> found, foundExtra; // записи пар решателя — горячие и холодные (номера точек, отскок)
        DeviceArray<std::uint8_t> patches[2];        // площадки пар в осях их тел — этого и прошлого кадра
        DeviceArray<int> active, activeStart;        // есть ли у пары точки; префиксная сумма этих признаков
        DeviceArray<int> inherited;                  // прошлый цвет пары
        DeviceArray<int> reused;                     // площадок без поиска с прошлого отчёта — по полосам
        DeviceArray<unsigned> deepest;               // наибольшее перекрытие (биты float) и точек глубже 5 мм — для отчёта
        size_t pairSize, patchSize, extraSize; // байт на пару в found, patches и foundExtra
        Contacts(const Device& d, int capacity, int pairBytes, int patchBytes, int extraBytes);
        void grow(size_t capacity);
    };
    // Шаг 3 — раскраска (CubeSystemColors.cpp): пары с точками подряд, их группы и цвета, записи пар подряд по цветам.
    struct Colors {
        DeviceArray<int> list, total;                    // пары с точками подряд и их число
        DeviceArray<std::uint8_t> colored, coloredExtra; // записи пар подряд по цветам — горячие и холодные
        DeviceArray<int> slotOf[2];                      // место пары по номеру в colored этого и прошлого кадра; −1 — пара без точек
        DeviceArray<int> pairColor[2];                   // цвет пары по номеру — этого и прошлого кадра
        DeviceArray<int> color, chosen, overflowRank, uncolored, colorCount, colorStart, colorFill;
        // Группы пар (пары одной пары тел подряд в list): признак начала, его префиксная сумма, места начал, первые пары, их число;
        // начало и число пар групп по цветам; тождество — головы групп без составных тел (группа — пара).
        DeviceArray<int> groupFlag, groupRank, groupHead, groupLeader, groupTotal, groupSlots, identity;
        DeviceArray<int> pairOfSlot; // номер пары на каждом месте списка по цветам — порядок пар малого острова
        DeviceArray<int> chain;      // число пар группы у каждого её места: пару из группы решает solveAlone
        DeviceArray<float> change;   // что пара группы сделала бы одна (PairChange на место) — только у составных тел
        DeviceArray<int>*head = nullptr, *leader = nullptr; // головы и первые пары групп этого кадра
        DeviceArray<unsigned long long> claim, used; // заявки тел в раунде раскраски и маски их занятых цветов
        size_t pairSize, extraSize; // байт на пару в colored и coloredExtra
        bool compound;              // есть ли составные тела: без них группа — пара, и change не нужен
        Colors(const Device& d, int dynamic, int capacity, int pairBytes, int extraBytes, bool compoundBodies);
        void grow(size_t capacity);
    };
    // Шаг 4 — острова (CubeSystemIslands.cpp).
    struct Islands {
        // Корни и признаки тел, тела и пары каждого корня; малые острова подряд — корни, размеры, начала, заполнение; тела и места
        // пар островов подряд; по местам пар — решается ли островом и цвет; пар больших островов по цветам.
        DeviceArray<int> parent, touched, bodiesIn, pairsIn, small, smallStart, islandRoot, islandTotal, bodyCount, pairCountIsland, bodyStart, pairStartIsland,
            bodyFill, pairFill, islandOf, islandBodies, islandPairs, inIsland, slotColor, bigCount, batches;
        // Память больших жёстких островов (IslandMemory в CubeIslandSolver.cu): числа решения и места пар — под rigidPairs пар,
        // отклик и цвета — по телам.
        DeviceArray<float> rigidRows, rigidDv, rigidDw;
        DeviceArray<int> rigidMarks;
        DeviceArray<unsigned long long> rigidUsed;
        Islands(const Device& d, int dynamic, int capacity, int rigidPairs);
        void grow(size_t capacity);
    };

    Scene scene;
    Broad broad;
    Contacts contacts;
    Colors colors;
    Islands islands;
    DeviceArray<int> blockSums; // суммы блоков префиксной суммы (CubeSystem::scan)
    DeviceArray<int> broken;    // подвижных тел с нечислами в позиции — для отчёта
    int current = 0;            // какой из двух кадров в patches, slotOf, pairColor, firstPair и pairCount — этот
    RigidArrays rigid;          // аргумент ядер: адреса массивов тел и кусков
    HullArrays hullArrays;      // аргумент ядер: адреса таблицы форм
    ConstantsF constants;

    Buffers(const Device& d, const HostScene& s, const ConstantsF& k, int capacity, int pairBytes, int patchBytes, int extraBytes, int rigidPairs);
    void growPairs(size_t capacity);
    size_t blockSumsFor(size_t capacity) const;
};

} // namespace kp::gpu
