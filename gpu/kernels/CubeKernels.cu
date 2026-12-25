// Массовый режим M2 (research/gpu.md): кадр кубов во float — на карте или на процессоре (host/HostKernels.cpp). Включается в
// конец Kernels.cu. Шаги кадра (CubeSystem::step) и их файлы:
//   1. CubeBroadPhase.cu — пары кусков: поза и мировой брусок куска, сетка, соседи с перекрывшимися брусками;
//   2. CubeManifolds.cu  — площадки пар (из прошлого кадра или поиск hullContactOf — тот же код, что у CPU) и их точки;
//   3. CubeColors.cu     — раскраска: у пар одного цвета нет общих подвижных тел, нить на пару решает их одновременно;
//   4. CubeIslands.cu    — острова: тела, связанные парами с точками;
//   5. CubeSolver.cu     — подшаги мягкого шага Box3D (Catto, «Solver2D», 2024): скорости, тёплый старт, толкание, позиции,
//                          расслабление, после подшагов — отскок; цвета идут друг за другом — Гаусс — Зейдель. Малый остров
//                          решается целиком одним блоком — CubeIslandSolver.cu.
// Что подшаг делает с одним телом и одной парой — CubeSubstep.h. Файлы включаются в порядке зависимостей.

#include "CubeBroadPhase.cu"
#include "CubeSubstep.h"
#include "CubeManifolds.cu"
#include "CubeColors.cu"
#include "CubeIslands.cu"
#include "CubeIslandSolver.cu"
#include "CubeSolver.cu"
