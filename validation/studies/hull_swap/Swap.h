#pragma once
// Подмена поиска точек контакта (study-hull-swap): одни и те же пары кубов летящей кучи — нашему поиску (hullContactOf и отбор
// четырёх точек patchOf, ядра процессора во float) и поиску Box3D (b3CollideHulls). Здесь — простые данные без типов движка:
// наш поиск собран в своей единице сборки с пространством имён kp_float (как gpu/host/HostKernels.cpp).

#include <utility>
#include <vector>

// Многогранник формы массивами: вершины (по 3 числа), грани (нормаль, сдвиг, начало и длина обхода), обходы, рёбра (по 4 числа:
// хвост, голова, левая и правая грани).
struct SwapHull {
    std::vector<float> vertices, normals, offsets;
    std::vector<int> faceFirst, faceCount, loops, edges;
    int outerFace = -1;
    float radius = 0;
};

// Поза тела: центр и поворот (w, x, y, z).
struct SwapPose {
    float p[3], q[4];
};

// Цена прохода по парам: наименьшее из повторов время, нс на пару; пар с точками, точек, попаданий в кэш оси.
struct SwapCost {
    double nsPerPair = 0;
    long touching = 0, points = 0, cacheHits = 0;
};

using SwapPairs = std::vector<std::pair<int, int>>;

// before — позы прошлого кадра (по ним заполняется кэш оси, если warm), now — позы, на которых мерится поиск.
SwapCost oursCost(const SwapHull& hull, const std::vector<SwapPose>& before, const std::vector<SwapPose>& now, const SwapPairs& pairs, float margin,
                  float tolerance, bool warm, int repeats);
// Наш поиск без кэша оси, оборванный после ступени stage (1 — развёртка тел, 2 — таблицы знаков дуг, 3 — ось, 4 — уточнение оси,
// 5 — отсечение граней, 6 — отбор четырёх точек; 7 — ось с таблицами только после граней, если грани тела не разделили): нс на пару.
double oursStageCost(const SwapHull& hull, const std::vector<SwapPose>& now, const SwapPairs& pairs, float margin, int stage, int repeats);
SwapCost box3dCost(float half, const std::vector<SwapPose>& before, const std::vector<SwapPose>& now, const SwapPairs& pairs, bool warm, int repeats);
