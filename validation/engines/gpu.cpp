// Массовый режим M2 — кубы на видеокарте во float (gpu/CubeSystem) — на общих сценах сравнения (common.h). Сцены с
// сочленениями пропускаются: на карте их пока нет. Материал — трение 0,5, как у Box3D в box3d.cpp.
//
//   compare-gpu [ПОДШАГОВ [ЧАСТОТА_КОНТАКТА]] — по умолчанию 4 и 30 Гц, как у Box3D

#include "common.h"

#include "CubeSystem.h"

#include <cstdlib>

using kp::gpu::CubeSystem;

int main(int argc, char** argv) {
    CubeSystem::Settings settings;
    settings.substeps = argc > 1 ? std::atoi(argv[1]) : 4;
    settings.contactHertz = argc > 2 ? float(std::atof(argv[2])) : 30;
    settings.gravity[1] = -float(kGravity);
    const std::string engine = "gpu " + std::to_string(settings.substeps) + " " + std::to_string(int(settings.contactHertz)) + " Гц";
    compare(engine, [&](const SceneSpec& s, const Play& play) {
        std::vector<CubeSystem::Box> boxes;
        for (const BoxSpec& b : s.boxes) {
            CubeSystem::Box box;
            box.half[0] = float(b.half.x), box.half[1] = float(b.half.y), box.half[2] = float(b.half.z);
            box.position[0] = float(b.at.x), box.position[1] = float(b.at.y), box.position[2] = float(b.at.z);
            box.orientation[0] = float(b.turn.w), box.orientation[1] = float(b.turn.x), box.orientation[2] = float(b.turn.y), box.orientation[3] = float(b.turn.z);
            box.velocity[0] = float(b.velocity.x), box.velocity[1] = float(b.velocity.y), box.velocity[2] = float(b.velocity.z);
            box.density = float(b.density), box.friction = 0.5f;
            boxes.push_back(box);
        }
        CubeSystem cubes(boxes, settings);
        play([&](double dt) { cubes.step(float(dt)), cubes.finish(); }, [&] { // finish — кадр готов на карте: время честное
            std::vector<State> st;
            for (const CubeSystem::State& o : cubes.states())
                st.push_back({{o.position[0], o.position[1], o.position[2]}, {o.orientation[0], o.orientation[1], o.orientation[2], o.orientation[3]},
                              {o.velocity[0], o.velocity[1], o.velocity[2]}, {o.spin[0], o.spin[1], o.spin[2]}, false});
            return st; });
    }, [](const SceneSpec& s) { return s.joints.empty(); });
}
