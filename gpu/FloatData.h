#pragma once
// Данные для модуля KernelsFloat (Real = float): те же структуры с полями float и перевод в них с CPU (double).

#include "kernels/Hulls.h"

#include <body/Body.h>

#include <cstdint>
#include <cstring>
#include <vector>

namespace kp::gpu {

struct ShapeDataF {
    int kind;
    float radius, halfLength, coreRadius, boundingRadius;
    int firstVertex, vertexCount;
};
struct HullFaceF {
    float normal[3], offset;
    int first, count;
    bool internal;
};
struct HullContactF {
    float normal[3];
    int count;
    bool faceOnB;
    float onA[HullContact::kPoints][3], onB[HullContact::kPoints][3], separation[HullContact::kPoints];
    std::uint32_t id[HullContact::kPoints];
};
constexpr int kMotionReals = 23; // MotionState — 23 числа Real подряд
constexpr int kStateFloats = 20; // SolverState модуля float (kernels/Cubes.h): три вектора, кватернион, масса, шесть чисел инерции;
                                 // скорость и вращение — первые шесть

inline std::vector<float> narrowMotion(const std::vector<Body>& bodies) {
    static_assert(sizeof(MotionState) == kMotionReals * sizeof(Real), "MotionState — только числа Real");
    std::vector<float> out;
    for (const MotionState& body : bodies) {
        Real values[kMotionReals];
        std::memcpy(values, &body, sizeof(values));
        for (Real value : values) out.push_back(float(value));
    }
    return out;
}

inline std::vector<ShapeDataF> narrowShapes(const std::vector<ShapeData>& shapes) {
    std::vector<ShapeDataF> out;
    for (const ShapeData& s : shapes)
        out.push_back({int(s.kind), float(s.radius), float(s.halfLength), float(s.coreRadius), float(s.boundingRadius), s.firstVertex, s.vertexCount});
    return out;
}

inline std::vector<HullFaceF> narrowFaces(const std::vector<HullFace>& faces) {
    std::vector<HullFaceF> out;
    for (const HullFace& f : faces) out.push_back({{float(f.normal.x), float(f.normal.y), float(f.normal.z)}, float(f.offset), f.first, f.count, f.internal});
    return out;
}

template <class From> std::vector<float> narrow(const std::vector<From>& values, int width) {
    std::vector<float> out;
    for (const From& value : values) {
        const Real* parts = reinterpret_cast<const Real*>(&value);
        for (int k = 0; k < width; ++k) out.push_back(float(parts[k]));
    }
    return out;
}

} // namespace kp::gpu
