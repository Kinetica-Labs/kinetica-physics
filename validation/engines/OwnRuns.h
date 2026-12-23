#pragma once
// Собственные симметрии сцены. Если отражение или поворот вокруг отвесной оси переводит сцену саму в себя, то и через любое время она обязана
// переходить в себя: и начало, и законы одинаковы (принцип Кюри). Образ считать не нужно — нарушение видно за один прогон.

#include "SymmetryRuns.h"

#include <string>

namespace hard {

struct OwnSymmetry {
    const char* key;
    double xx, xz, zx, zz; // x′ = xx x + xz z, z′ = zx x + zz z от оси через центр подвижных тел
};
inline constexpr OwnSymmetry kOwnSymmetries[] = {{"mirror-x", -1, 0, 0, 1}, {"mirror-z", 1, 0, 0, -1}, {"half-turn", -1, 0, 0, -1}, {"quarter-turn", 0, 1, -1, 0}, {"diagonal", 0, 1, 1, 0}};

struct Corner { int body; size_t vertex; };
struct Matched {
    OwnSymmetry g;
    kp::Vector3 axis;
    std::vector<std::pair<Corner, Corner>> corners; // вершина и та, в которую она переходит
};

inline kp::Vector3 placeOf(const kp::World& world, Corner c) {
    const kp::Body& body = world.bodies()[size_t(c.body)];
    return body.position + body.orientation.rotate(verticesOf(body)[c.vertex]);
}
inline kp::Vector3 turned(kp::Vector3 v, const OwnSymmetry& g) { return {kp::Real(g.xx) * v.x + kp::Real(g.xz) * v.z, v.y, kp::Real(g.zx) * v.x + kp::Real(g.zz) * v.z}; }

// Вершины всех тел, переведённые в вершины; пусто — сцена этой симметрии не имеет.
inline Matched matched(const kp::World& start, const OwnSymmetry& g) {
    Matched m{g, {}, {}};
    int moving = 0;
    for (const kp::Body& body : start.bodies())
        if (!body.isStatic()) m.axis = m.axis + body.position, ++moving;
    m.axis = kp::Real(1.0 / moving) * m.axis, m.axis.y = 0;
    std::vector<Corner> all;
    for (size_t i = 0; i < start.bodies().size(); ++i)
        for (size_t v = 0; v < verticesOf(start.bodies()[i]).size(); ++v) all.push_back({int(i), v});
    for (const Corner& from : all) {
        const kp::Vector3 image = turned(placeOf(start, from) - m.axis, g) + m.axis, speed = turned(start.bodies()[size_t(from.body)].linearVelocity(), g);
        const auto same = [&](const Corner& to) {
            const kp::Body &a = start.bodies()[size_t(from.body)], &b = start.bodies()[size_t(to.body)];
            return (placeOf(start, to) - image).length() < 1e-9 && a.isStatic() == b.isStatic() && kp::abs(a.mass.inverseMass - b.mass.inverseMass) <= 1e-9 * a.mass.inverseMass &&
                   (b.linearVelocity() - speed).length() < 1e-9 && a.angularMomentum.length() + b.angularMomentum.length() == 0;
        };
        const auto to = std::find_if(all.begin(), all.end(), same);
        if (to == all.end()) return m.corners.clear(), m;
        if (!start.bodies()[size_t(from.body)].isStatic()) m.corners.push_back({from, *to});
    }
    return m;
}

inline double broken(const kp::World& now, const Matched& m) {
    double most = 0;
    for (const auto& [from, to] : m.corners) most = std::max(most, double((turned(placeOf(now, from) - m.axis, m.g) + m.axis - placeOf(now, to)).length()));
    return most;
}

// Один прогон сцены: наибольшее нарушение каждой её собственной симметрии. У столбиков каждый симметричен ещё и вокруг своей оси («axis»):
// уйти вбок ему некуда, поэтому уход и есть нарушение.
inline void compareOwn(const char* engine, const Engine& make, const HardScene& scene) {
    const kp::World start = scene.build(1.1);
    std::vector<Matched> found;
    for (const OwnSymmetry& g : kOwnSymmetries)
        if (Matched m = matched(start, g); !m.corners.empty()) found.push_back(m);
    if (found.empty()) return;
    kp::World world = start;
    const Stepper step = make(world);
    std::vector<double> worst(found.size()), last(found.size());
    double moved = 0;
    for (int k = 0; k < 300; ++k) {
        step(world, 1.0 / 60), moved = std::max(moved, scene.moved(start, world));
        for (size_t i = 0; i < found.size(); ++i) last[i] = broken(world, found[i]), worst[i] = std::max(worst[i], last[i]);
    }
    const auto print = [&](const std::string& key, double gap, double end) {
        const auto millimetres = [](double metres) { return metres < 1e6 ? 1e3 * metres : 1e9; };
        std::printf("{\"engine\": \"%s\", \"scene\": \"%s\", \"symmetry\": \"own %s\", \"gap_mm\": %.4g, \"end_mm\": %.4g, \"moved_mm\": %.4g, \"image_moved_mm\": %.4g, \"limit_mm\": %.4g}\n",
                    engine, scene.key, key.c_str(), millimetres(gap), millimetres(end), millimetres(moved), millimetres(moved), 1e3 * scene.limit);
    };
    for (size_t i = 0; i < found.size(); ++i) print(found[i].g.key, worst[i], last[i]);
    if (std::strcmp(scene.key, "rain") == 0) print("axis", moved, scene.moved(start, world));
    std::fflush(stdout);
}

} // namespace hard
