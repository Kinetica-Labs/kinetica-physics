// Массовый режим M2 — тела на видеокарте во float (gpu/CubeSystem) — на общих сценах сравнения (common.h). Материал —
// трение 0,5, как у Box3D в box3d.cpp. Сцена со сложными телами (BoxSpec::hulls) или с сочленениями идёт телами движка
// (bodies.h), остальные — брусками. Сочленения — с мягкостью по умолчанию: 60 Гц, как у Box3D.
//
//   compare-gpu [ПОДШАГОВ [ЧАСТОТА_КОНТАКТА]] — по умолчанию 4 и 30 Гц, как у Box3D
//   KP_RECYCLE=метров — сдвиг точек пары, до которого площадка переносится без поиска (Settings::recycleDistance)
//   KP_PAIR_COUNTS=1 — в среднем за кадр: пар, пар с точками и площадок, перенесённых без поиска (CubeSystem::report)
//   KP_SHOCK=1 — проход по опорам в малых островах (Settings::shockPropagation)

#include "bodies.h"
#include "common.h"

#include "CubeBodies.h"

#include <joints/BallAndSocketJoint.h>
#include <joints/FixedJoint.h>
#include <joints/HingeJoint.h>
#include <joints/SliderJoint.h>

#include <algorithm>
#include <cstdlib>
#include <memory>

using kp::gpu::CubeSystem;

// Тела сцены для CubeSystem: трение 0,5, у подвижных и ведомых — скорость сцены.
std::vector<kp::Body> bodiesOf(const SceneSpec& s) {
    BodyMaker make;
    std::vector<kp::Body> bodies;
    for (const BoxSpec& b : s.boxes) {
        kp::Body body = make(b);
        body.friction = 0.5;
        if (b.density != 0) body.linearMomentum = (1 / body.mass.inverseMass) * kp::Vector3{b.velocity.x, b.velocity.y, b.velocity.z};
        else body.drivenVelocity = {b.velocity.x, b.velocity.y, b.velocity.z};
        bodies.push_back(body);
    }
    return bodies;
}

// Сочленения сцены для CubeSystem — сочленения движка: жёсткое, шарнир или ползун с приводом и пределами.
kp::JointSet jointsOf(const SceneSpec& s, const std::vector<kp::Body>& bodies) {
    kp::JointSet joints;
    for (const JointSpec& j : s.joints) {
        const kp::Body &a = bodies[size_t(j.a)], &b = bodies[size_t(j.b)];
        const kp::Vector3 anchor{j.anchor.x, j.anchor.y, j.anchor.z}, axis{j.axis.x, j.axis.y, j.axis.z};
        if (j.link == Link::Weld) joints.add(kp::FixedJoint(j.a, a, j.b, b, anchor));
        else if (j.link == Link::Slider) drive(joints.add(kp::SliderJoint(j.a, a, j.b, b, anchor, axis)), j);
        else if (j.link == Link::Ball) joints.add(kp::BallAndSocketJoint(j.a, a, j.b, b, anchor));
        else drive(joints.add(kp::HingeJoint(j.a, a, j.b, b, anchor, axis)), j);
    }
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
        if (std::any_of(s.boxes.begin(), s.boxes.end(), [](const BoxSpec& b) { return b.group != 0; }))
            throw std::runtime_error("compare-gpu: группы столкновений не описаны");
        for (const BoxSpec& b : s.boxes) {
            CubeSystem::Box box;
            box.half[0] = float(b.half.x), box.half[1] = float(b.half.y), box.half[2] = float(b.half.z);
            box.position[0] = float(b.at.x), box.position[1] = float(b.at.y), box.position[2] = float(b.at.z);
            box.orientation[0] = float(b.turn.w), box.orientation[1] = float(b.turn.x), box.orientation[2] = float(b.turn.y), box.orientation[3] = float(b.turn.z);
            box.velocity[0] = float(b.velocity.x), box.velocity[1] = float(b.velocity.y), box.velocity[2] = float(b.velocity.z);
            box.density = float(b.density), box.friction = 0.5f;
            boxes.push_back(box);
        }
        const bool asBodies = !s.joints.empty() || std::any_of(s.boxes.begin(), s.boxes.end(), [](const BoxSpec& b) { return compound(b); });
        const std::vector<kp::Body> bodies = asBodies ? bodiesOf(s) : std::vector<kp::Body>{};
        const std::unique_ptr<CubeSystem> system = asBodies ? std::make_unique<CubeSystem>(bodies, settings, jointsOf(s, bodies)) : std::make_unique<CubeSystem>(boxes, settings);
        CubeSystem& cubes = *system;
        const bool counted = std::getenv("KP_PAIR_COUNTS") != nullptr;
        double pairs = 0, touching = 0, reused = 0;
        int frames = 0;
        play([&](double dt) {
            for (const PushSpec& p : s.pushes) cubes.bodies().applyForce(p.body, {{p.force.x, p.force.y, p.force.z}, {p.torque.x, p.torque.y, p.torque.z}});
            cubes.step(float(dt)), cubes.finish(); // finish — кадр готов на карте: время честное
            if (counted) {
                const CubeSystem::Report r = cubes.report(); // reused — площадок без поиска с прошлого отчёта, то есть за кадр
                pairs += r.pairs, touching += r.touching, reused += r.reused, ++frames;
            }
        }, [&] {
            std::vector<State> st;
            for (const CubeSystem::State& o : cubes.states())
                st.push_back({{o.position[0], o.position[1], o.position[2]}, {o.orientation[0], o.orientation[1], o.orientation[2], o.orientation[3]},
                              {o.velocity[0], o.velocity[1], o.velocity[2]}, {o.spin[0], o.spin[1], o.spin[2]}, false});
            return st; });
        if (counted && frames > 0)
            std::printf("пары за кадр: %.0f, с точками %.0f, площадок без поиска %.0f\n", pairs / frames, touching / frames, reused / frames);
    });
}
