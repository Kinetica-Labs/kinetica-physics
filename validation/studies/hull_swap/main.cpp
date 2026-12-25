// Подмена поиска точек контакта (study-hull-swap). Летящая куча массового режима (RAIN=кубов, RAIN_SPEED=м/с — сцена сравнения
// common.h) идёт на процессоре; на кадрах F и F + 1 снимаются позы, пары кубов — по охвату с запасом margin. На позах кадра
// F + 1 (ось прошлого кадра — с кадра F) их считают наш поиск и b3CollideHulls Box3D: нс на пару, пар с точками, точек.
// Запуск: study-hull-swap [кадры через запятую, по умолчанию 20,60,110] [подшагов 8] [Гц 60]; одним потоком (KP_THREADS=1).
// Цели CMake нет: обе стороны держат ядра массового режима под одними именами, сборка — вручную (clang++, сборка с KP_HOST_AVX2
// и Box3D из validation/engines):
//   clang++ -O3 -std=gnu++17 -mavx2 -ffp-contract=off -fno-math-errno -Iinclude -Isrc -c OurSide.cpp -o swap-our.o
//   clang++ -O3 -DNDEBUG -std=gnu++17 -I<box3d>/include -c Box3dSide.cpp -o swap-box3d.o
//   clang++ -O3 -std=gnu++17 -ffp-contract=off -Iinclude -Isrc -Igpu main.cpp swap-our.o swap-box3d.o libkinetica-gpu.a
//           libkinetica-kernels-host.a libkinetica-physics.a libbox3d.a -Wl,--allow-multiple-definition -o study-hull-swap

#include "Swap.h"

#include "../../engines/common.h"

#include <CubeSystem.h>
#include <collision/shapes/ConvexHull.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <sstream>

namespace {
SwapHull hullOf(const kp::HullView& v) {
    SwapHull h;
    for (int i = 0; i < v.vertexCount; ++i) h.vertices.insert(h.vertices.end(), {float(v.vertices[i].x), float(v.vertices[i].y), float(v.vertices[i].z)});
    int loopLength = 0;
    for (int f = 0; f < v.faceCount; ++f) {
        const kp::HullFace& face = v.faces[f];
        h.normals.insert(h.normals.end(), {float(face.normal.x), float(face.normal.y), float(face.normal.z)});
        h.offsets.push_back(float(face.offset)), h.faceFirst.push_back(face.first), h.faceCount.push_back(face.count);
        loopLength = std::max(loopLength, face.first + face.count);
    }
    h.loops.assign(v.loops, v.loops + loopLength);
    for (int e = 0; e < v.edgeCount; ++e) h.edges.insert(h.edges.end(), {v.edges[e].tail, v.edges[e].head, v.edges[e].left, v.edges[e].right});
    h.outerFace = v.outerFace, h.radius = float(v.boundingRadius);
    return h;
}

// Пары кубов, у которых охваты с запасом margin пересекаются: сетка с ячейкой в охват.
SwapPairs pairsOf(const std::vector<SwapPose>& poses, const std::vector<int>& cubes, float reach) {
    std::map<std::tuple<int, int, int>, std::vector<int>> cells;
    const auto cellOf = [&](const SwapPose& p) { return std::make_tuple(int(std::floor(p.p[0] / reach)), int(std::floor(p.p[1] / reach)), int(std::floor(p.p[2] / reach))); };
    for (int c : cubes) cells[cellOf(poses[size_t(c)])].push_back(c);
    SwapPairs pairs;
    for (int a : cubes) {
        const auto [x, y, z] = cellOf(poses[size_t(a)]);
        for (int dx = -1; dx <= 1; ++dx)
            for (int dy = -1; dy <= 1; ++dy)
                for (int dz = -1; dz <= 1; ++dz) {
                    const auto found = cells.find({x + dx, y + dy, z + dz});
                    if (found == cells.end()) continue;
                    for (int b : found->second) {
                        const float* p = poses[size_t(a)].p;
                        const float* q = poses[size_t(b)].p;
                        const float d2 = (p[0] - q[0]) * (p[0] - q[0]) + (p[1] - q[1]) * (p[1] - q[1]) + (p[2] - q[2]) * (p[2] - q[2]);
                        if (a < b && d2 < reach * reach) pairs.push_back({a, b});
                    }
                }
    }
    return pairs;
}

std::vector<SwapPose> posesOf(kp::gpu::CubeSystem& cubes) {
    std::vector<SwapPose> poses;
    for (const kp::gpu::CubeSystem::State& s : cubes.states())
        poses.push_back({{s.position[0], s.position[1], s.position[2]}, {s.orientation[0], s.orientation[1], s.orientation[2], s.orientation[3]}});
    return poses;
}

void report(const char* who, const SwapCost& c, size_t pairs) {
    std::printf("  %-8s %7.1f нс на пару  %8.2f мс на все  пар с точками %6ld  точек %7ld  ось та же %6ld\n", who, c.nsPerPair, c.nsPerPair * double(pairs) * 1e-6,
                c.touching, c.points, c.cacheHits);
}
} // namespace

int main(int argc, char** argv) {
    std::vector<int> frames{20, 60, 110};
    if (argc > 1) {
        frames.clear();
        std::stringstream list(argv[1]);
        for (std::string f; std::getline(list, f, ',');) frames.push_back(std::atoi(f.c_str()));
    }
    kp::gpu::CubeSystem::Settings settings;
    settings.substeps = argc > 2 ? std::atoi(argv[2]) : 8;
    settings.contactHertz = argc > 3 ? float(std::atof(argv[3])) : 60;
    settings.staticHertz = 2 * settings.contactHertz;
    settings.gravity[1] = -float(gravity());
    const char* count = std::getenv("RAIN");
    const SceneSpec scene = rain(count ? std::atoi(count) : 20000);
    std::vector<kp::gpu::CubeSystem::Box> boxes;
    std::vector<int> cubes;
    for (const BoxSpec& b : scene.boxes) {
        kp::gpu::CubeSystem::Box box;
        box.half[0] = float(b.half.x), box.half[1] = float(b.half.y), box.half[2] = float(b.half.z);
        box.position[0] = float(b.at.x), box.position[1] = float(b.at.y), box.position[2] = float(b.at.z);
        box.orientation[0] = float(b.turn.w), box.orientation[1] = float(b.turn.x), box.orientation[2] = float(b.turn.y), box.orientation[3] = float(b.turn.z);
        box.velocity[0] = float(b.velocity.x), box.velocity[1] = float(b.velocity.y), box.velocity[2] = float(b.velocity.z);
        box.density = float(b.density), box.friction = 0.5f;
        if (b.density > 0) cubes.push_back(int(boxes.size()));
        boxes.push_back(box);
    }
    const float half = 0.05f, margin = 0.02f; // кубы дождя; запас — как speculative distance Box3D (4 · 5 мм)
    const kp::ConvexHull shape = kp::ConvexHull::box({half, half, half});
    const SwapHull hull = hullOf(viewOf(shape));
    kp::gpu::CubeSystem system(boxes, settings);
    const float dt = 1.0f / 60, reach = 2 * hull.radius + margin;
    std::printf("кубов %zu, подшагов %d, %g Гц; запас %g м, допуск оси %g м\n", cubes.size(), settings.substeps, double(settings.contactHertz), double(margin),
                double(settings.recycleDistance));
    int frame = 0;
    for (int f : frames) {
        while (frame < f) system.step(dt), system.finish(), ++frame;
        const std::vector<SwapPose> before = posesOf(system);
        system.step(dt), system.finish(), ++frame;
        const std::vector<SwapPose> now = posesOf(system);
        const SwapPairs pairs = pairsOf(now, cubes, reach);
        std::printf("кадр %d: пар по охвату %zu\n", frame, pairs.size());
        for (const bool warm : {false, true}) {
            std::printf(" %s\n", warm ? "ось прошлого кадра" : "без кэша оси");
            report("наш", oursCost(hull, before, now, pairs, margin, settings.recycleDistance, warm, 5), pairs.size());
            report("Box3D", box3dCost(half, before, now, pairs, warm, 5), pairs.size());
        }
        std::printf(" ступени нашего поиска без кэша, нс на пару (нарастающим итогом):");
        for (int stage = 1; stage <= 7; ++stage) std::printf(" %d: %.1f", stage, oursStageCost(hull, now, pairs, margin, stage, 5));
        std::printf("\n");
    }
}
