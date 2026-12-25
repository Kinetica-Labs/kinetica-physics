// Ядра массового режима, собранные для процессора: таблица «имя — исполнение блоков» для host/HostDriver.cpp. Ядра считают во
// float, движок — в double, а два kp::Vector3 в одной программе не уживаются: в этой единице сборки пространство имён движка
// зовётся иначе.

#include <cstddef>
#include <tuple>
#include <type_traits>
#include <utility>
#if defined(__SSE__)
#include <immintrin.h> // широкие команды (WidePairs.h): до переименования пространства имён движка
#endif
#include "math/Transpose8.h"
#ifdef __AVX2__
using kp::simd::transpose;
#endif

#define kp kp_float
#define KP_REAL float
#define KP_HOST_KERNELS
#include "math/SpinWait.h" // ожидание решателя пачками (cubeWideSolveColors): после переименования — kp_float::relax
#include "../kernels/Kernels.cu"

namespace {

// Блоки [first, last) ядра Kernel: threads нитей в блоке, из них исполняются lanes первых. Ядро встроено в цикл нитей, его
// аргументы прочитаны один раз.
template <auto Kernel, class... A, size_t... I>
void runWith(void (*)(A...), void** a, std::index_sequence<I...>, unsigned first, unsigned last, unsigned threads, unsigned lanes) {
    const std::tuple<std::decay_t<A>...> arguments{*static_cast<std::remove_reference_t<A>*>(a[I])...};
    blockDim = {threads, 1, 1};
    for (unsigned block = first; block < last; ++block) {
        blockIdx = {block, 0, 0};
        for (unsigned lane = 0; lane < lanes; ++lane) threadIdx = {lane, 0, 0}, Kernel(std::get<I>(arguments)...);
    }
}
template <auto Kernel, class... A> void runRange(void (*kernel)(A...), void** a, unsigned first, unsigned last, unsigned threads, unsigned lanes) {
    runWith<Kernel>(kernel, a, std::index_sequence_for<A...>{}, first, last, threads, lanes);
}

struct Entry {
    const char* name;
    void (*run)(void** arguments, unsigned first, unsigned last, unsigned threads, unsigned lanes);
    int blockwise; // блок считает одна нить: ядро идёт по блоку само (барьеры, blockRange) или берёт работу счётчиком
};
#define KERNEL(name, blockwise) {#name, [](void** a, unsigned first, unsigned last, unsigned threads, unsigned lanes) { runRange<&name>(&name, a, first, last, threads, lanes); }, blockwise},
const Entry kTable[] = {
    KERNEL(advanceBodies, 0)
    KERNEL(reachBounds, 0)
    KERNEL(closestPairs, 0)
    KERNEL(hullContacts, 0)
    KERNEL(layout, 0)
    KERNEL(empty, 0)
    KERNEL(multiplyAdd64, 0)
    KERNEL(multiplyAdd32, 0)
    KERNEL(spherePredict, 0)
    KERNEL(gridClear, 0)
    KERNEL(gridCount, 0)
    KERNEL(gridScanBlocks, 1)
    KERNEL(gridScanSums, 0)
    KERNEL(gridAddOffsets, 0)
    KERNEL(gridScatter, 0)
    KERNEL(gridSortRanges, 0)
    KERNEL(sphereGather, 0)
    KERNEL(sphereSolveCells, 0)
    KERNEL(sphereUpdate, 0)
    KERNEL(sphereDeepest, 0)
    KERNEL(cubeFrameStart, 0)
    KERNEL(cubePlacePieces, 0)
    KERNEL(cubePieceExtent, 0)
    KERNEL(cubeGridCount, 0)
    KERNEL(cubeSortPairs, 0)
    KERNEL(cubeCellRecords, 0)
    KERNEL(cubePairCount, 0)
    KERNEL(cubeRepeatDepths, 0)
    KERNEL(cubePairWrite, 0)
    KERNEL(cubeManifolds, 0)
    KERNEL(cubeFlightStart, 0)
    KERNEL(cubeFlightGrounded, 0)
    KERNEL(cubeIntegrateVelocities, 0)
    KERNEL(cubeIntegratePositions, 0)
    KERNEL(cubeFrameEnd, 0)
    KERNEL(cubeCompact, 0)
    KERNEL(cubeInheritColors, 0)
    KERNEL(cubeClearClaims, 0)
    KERNEL(cubeClaim, 0)
    KERNEL(cubeTakeColor, 0)
    KERNEL(cubeGroupStarts, 0)
    KERNEL(cubeGroupLeaders, 0)
    KERNEL(cubeColorCount, 1)
    KERNEL(cubeColorScatter, 1)
    KERNEL(cubeOverflowFlags, 0)
    KERNEL(cubeCopyPairs, 1)
    KERNEL(cubeSolveOverflow, 0)
    KERNEL(cubeImpacts, 0)
    KERNEL(cubeSolvePairs, 0)
    KERNEL(cubeSolveGroups, 0)
    KERNEL(cubeIslandReset, 0)
    KERNEL(cubeIslandUnite, 0)
    KERNEL(cubeIslandBodies, 1)
    KERNEL(cubeIslandPairs, 1)
    KERNEL(cubeIslandSmall, 0)
    KERNEL(cubeIslandSizes, 0)
    KERNEL(cubeIslandScatterBodies, 0)
    KERNEL(cubeIslandScatterPairs, 1)
    KERNEL(cubeSolveIslands, 1)
    KERNEL(cubeSolveUnevenIslands, 1)
    KERNEL(cubeWidePrepare, 0)
    KERNEL(cubeWidePlace, 0)
    KERNEL(cubeWideSolve, 0)
    KERNEL(cubeWideSolveColors, 1)
    KERNEL(cubeWideKeep, 0)
    KERNEL(cubeBroken, 0)
    KERNEL(cubeLayout, 0)
    KERNEL(cubeSolveJoints, 0)
    KERNEL(cubeSolveDrivenJoints, 0)
    KERNEL(cubeIslandPin, 0)
    KERNEL(cubeJointLayout, 0)
    KERNEL(cubeApplyForces, 0)
    KERNEL(cubeBlast, 0)
    KERNEL(cubeRest, 0)
    KERNEL(cubeWakeSpread, 0)
    KERNEL(cubeSleepMark, 0)
    KERNEL(cubeSleep, 0)
};

} // namespace

extern "C" const void* kpHostKernels(int* count) {
    *count = int(sizeof(kTable) / sizeof(kTable[0]));
    return kTable;
}
