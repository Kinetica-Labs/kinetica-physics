// Массовый режим M2 — тела на видеокарте во float (gpu/CubeSystem) — на общих сценах сравнения (common.h). Материал —
// трение 0,5, как у Box3D в box3d.cpp. Сцена со сложными телами (BoxSpec::hulls) или с сочленениями идёт телами движка
// (bodies.h), остальные — брусками. Сочленения — с мягкостью по умолчанию: 60 Гц, как у Box3D.
//
//   compare-gpu [ПОДШАГОВ [ЧАСТОТА_КОНТАКТА]] — по умолчанию 4 и 30 Гц, как у Box3D
//   KP_RECYCLE=метров — сдвиг точек пары, до которого площадка переносится без поиска (Settings::recycleDistance)
//   KP_SHOCK=1 — проход по опорам в малых островах (Settings::shockPropagation)

#include "bodies.h"
#include "common.h"

#include "CubeSystem.h"

#include <algorithm>
#include <cstdlib>
#include <memory>

using kp::gpu::CubeSystem;

// Тела сцены для CubeSystem: трение 0,5, у подвижных — скорость сцены.
std::vector<kp::Body> bodiesOf(const SceneSpec& s) {
    BodyMaker make;
    std::vector<kp::Body> bodies;
    for (const BoxSpec& b : s.boxes) {
        kp::Body body = make(b);
        body.friction = 0.5;
        if (b.density != 0) body.linearMomentum = (1 / body.mass.inverseMass) * kp::Vector3{b.velocity.x, b.velocity.y, b.velocity.z};
        bodies.push_back(body);
    }
    return bodies;
}

// Сочленения сцены для CubeSystem: сварка или шарнир вокруг оси z мира.
std::vector<CubeSystem::Joint> jointsOf(const SceneSpec& s) {
    std::vector<CubeSystem::Joint> joints;
    for (const JointSpec& j : s.joints)
        joints.push_back({j.a, j.b, j.weld ? CubeSystem::JointKind::Weld : CubeSystem::JointKind::Hinge, {float(j.anchor.x), float(j.anchor.y), float(j.anchor.z)}, {0, 0, 1}});
    return joints;
}

int main(int argc, char** argv) {
    CubeSystem::Settings settings;
    settings.substeps = argc > 1 ? std::atoi(argv[1]) : 4;
    settings.contactHertz = argc > 2 ? float(std::atof(argv[2])) : 30;
    settings.staticHertz = argc > 3 ? float(std::atof(argv[3])) : 2 * settings.contactHertz;
    settings.gravity[1] = -float(gravity());
    if (const char* recycle = std::getenv("KP_RECYCLE")) settings.recycleDistance = float(std::atof(recycle));
    if (const char* rigid = std::getenv("KP_RIGID_PAIRS")) settings.rigidPairs = std::atoi(rigid);
    settings.shockPropagation = std::getenv("KP_SHOCK") != nullptr;
    const std::string engine = "gpu " + std::to_string(settings.substeps) + " " + std::to_string(int(settings.contactHertz)) + " и " + std::to_string(int(settings.staticHertz)) + " Гц";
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
        const bool asBodies = !s.joints.empty() || std::any_of(s.boxes.begin(), s.boxes.end(), [](const BoxSpec& b) { return !b.hulls.empty(); });
        const std::unique_ptr<CubeSystem> system = asBodies ? std::make_unique<CubeSystem>(bodiesOf(s), settings, jointsOf(s)) : std::make_unique<CubeSystem>(boxes, settings);
        CubeSystem& cubes = *system;
        play([&](double dt) { cubes.step(float(dt)), cubes.finish(); }, [&] { // finish — кадр готов на карте: время честное
            std::vector<State> st;
            for (const CubeSystem::State& o : cubes.states())
                st.push_back({{o.position[0], o.position[1], o.position[2]}, {o.orientation[0], o.orientation[1], o.orientation[2], o.orientation[3]},
                              {o.velocity[0], o.velocity[1], o.velocity[2]}, {o.spin[0], o.spin[1], o.spin[2]}, false});
            return st; });
    });
}
