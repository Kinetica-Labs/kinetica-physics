#pragma once
// Пары тел для сверки GJK на карте с CPU (GjkProbe.cpp, FloatProbe.cpp): пары близких тел стандартных сцен после 30
// кадров и случайные пары всех 16 сочетаний форм — от глубокого перекрытия до зазора; у каждой четвёртой пары предела
// нет, у остальных он 2 см.

#include <body/Body.h>
#include "../../examples/scenes/StandardScenes.h"

#include <limits>
#include <vector>

namespace kp::gpu {

struct PairInput {
    std::vector<Body> bodies;
    std::vector<int> pairs; // по два номера на пару
    std::vector<Real> farther;
    void add(int a, int b) { pairs.push_back(a), pairs.push_back(b), farther.push_back(pairs.size() % 4 ? Real(0.02) : std::numeric_limits<Real>::infinity()); }
};

// Пары тел каждой стандартной сцены, у которых охватывающие шары не дальше метра друг от друга.
inline PairInput sceneInput() {
    PairInput input;
    for (const StandardScene& scene : standardScenes()) {
        World world = scene.build();
        world.method = StepMethod::Realtime;
        for (int frame = 0; frame < 30; ++frame) {
            if (scene.control) scene.control(world, frame / 60.0);
            world.step(1 / 60.0);
        }
        const int first = int(input.bodies.size());
        input.bodies.insert(input.bodies.end(), world.bodies().begin(), world.bodies().end());
        for (int i = first; i < int(input.bodies.size()); ++i)
            for (int j = i + 1; j < int(input.bodies.size()); ++j) {
                const Body &a = input.bodies[size_t(i)], &b = input.bodies[size_t(j)];
                if (a.shape && b.shape && !(a.isStatic() && b.isStatic()) && (a.position - b.position).length() < a.boundingRadius() + b.boundingRadius() + 1) input.add(i, j);
            }
    }
    return input;
}

inline Body shapeNumber(int kind, Vector3 at) {
    return kind == 0 ? Body::sphere(Real(0.3), 1, at) : kind == 1 ? Body::capsule(Real(0.4), Real(0.2), 1, at)
         : kind == 2 ? Body::cylinder(Real(0.3), Real(0.25), 1, at) : Body::box({Real(0.5), Real(0.3), Real(0.2)}, 1, at);
}

// Пары по очереди всех 16 сочетаний форм; второе тело — рядом с первым: от глубокого перекрытия до зазора. firstKind —
// первая форма по shapeNumber: 3 — только бруски.
inline PairInput randomInput(int count, int firstKind = 0) {
    const int kinds = 4 - firstKind;
    PairInput input;
    for (int k = 0; k < count; ++k) {
        const Real a = Real((k * 7919) % 1000) / 1000, b = Real((k * 104729) % 997) / 997, c = Real((k * 1299709) % 991) / 991;
        const Vector3 at{40 * a, 40 * b, 40 * c}, offset{Real(1.6) * (b - Real(0.5)), Real(1.6) * (c - Real(0.5)), Real(1.6) * (a - Real(0.5))};
        Body first = shapeNumber(firstKind + k % kinds, at), second = shapeNumber(firstKind + k / kinds % kinds, at + offset);
        first.orientation = Quaternion{a - Real(0.5), b - Real(0.5), c - Real(0.5), Real(0.3)}.unit();
        second.orientation = Quaternion{c - Real(0.5), Real(0.2), a - Real(0.5), b - Real(0.5)}.unit();
        input.bodies.push_back(first), input.bodies.push_back(second);
        input.add(2 * k, 2 * k + 1);
    }
    return input;
}

} // namespace kp::gpu
