#include "CubeJoints.h"

#include <algorithm>
#include <cstring>
#include <stdexcept>

namespace kp::gpu {
namespace {

// Зеркало SolverJoint модуля float (kernels/JointKernels.cu); раскладку сверяет cubeJointLayout.
struct JointF {
    int a, b, lockedTurns;
    float anchorA[3], anchorB[3], axisA[3], axisB[3], rest[4], linearImpulse[3], angularImpulse[3];
};

void store(float* to, Vector3 v) { to[0] = float(v.x), to[1] = float(v.y), to[2] = float(v.z); }

// Запись сочленения: общая точка и ось — в осях каждого тела, поворот B в осях A — как при создании.
JointF recordOf(const CubeSystem::Joint& joint, const std::vector<Body>& bodies, const std::vector<int>& order) {
    const Body &a = bodies[size_t(joint.a)], &b = bodies[size_t(joint.b)];
    const Vector3 anchor{joint.anchor[0], joint.anchor[1], joint.anchor[2]}, given{joint.axis[0], joint.axis[1], joint.axis[2]};
    const Vector3 axis = (1 / given.length()) * given;
    const Quaternion rest = a.orientation.conjugate() * b.orientation;
    JointF record{order[size_t(joint.a)], order[size_t(joint.b)], joint.kind == CubeSystem::JointKind::Ball ? 0 : joint.kind == CubeSystem::JointKind::Hinge ? 2 : 3,
                  {}, {}, {}, {}, {float(rest.w), float(rest.x), float(rest.y), float(rest.z)}, {}, {}};
    store(record.anchorA, a.orientation.rotateInverse(anchor - a.position)), store(record.anchorB, b.orientation.rotateInverse(anchor - b.position));
    store(record.axisA, a.orientation.rotateInverse(axis)), store(record.axisB, b.orientation.rotateInverse(axis));
    return record;
}

// Цвет каждого сочленения: наименьший, не занятый ни одним из его подвижных тел, — по порядку сочленений (жадная раскраска рёбер).
std::vector<int> colorsOf(const std::vector<JointF>& records, int dynamic) {
    std::vector<std::vector<bool>> taken(static_cast<size_t>(dynamic));
    std::vector<int> colors;
    for (const JointF& record : records) {
        const auto busy = [&](int body, size_t color) { return body < dynamic && color < taken[size_t(body)].size() && taken[size_t(body)][color]; };
        size_t color = 0;
        while (busy(record.a, color) || busy(record.b, color)) ++color;
        for (int body : {record.a, record.b})
            if (body < dynamic) taken[size_t(body)].resize(std::max(taken[size_t(body)].size(), color + 1)), taken[size_t(body)][color] = true;
        colors.push_back(int(color));
    }
    return colors;
}

template <class T> std::vector<T> sortedUnique(std::vector<T> values) {
    std::sort(values.begin(), values.end());
    values.erase(std::unique(values.begin(), values.end()), values.end());
    return values;
}

} // namespace

CubeJoints::CubeJoints(const Device& device, const std::vector<CubeSystem::Joint>& joints, const std::vector<Body>& bodies, const std::vector<int>& order, int dynamic)
    : device_(device), solve_(device.function("cubeSolveJoints")), pin_(device.function("cubeIslandPin")),
      records_(device, joints.size() * sizeof(JointF)), jointed_(device, 2 * joints.size()), joined_(device, joints.size()) {
    DeviceArray<int> size(device, 1);
    void* layout[] = {size.argument()};
    device.launch(device.function("cubeJointLayout"), 1, layout), device.synchronize();
    std::vector<int> got;
    size.download(got);
    if (got[0] != int(sizeof(JointF))) throw std::runtime_error("CubeJoints: раскладка сочленения у модуля float не та");
    std::vector<JointF> records;
    for (const CubeSystem::Joint& joint : joints) {
        if (bodies[size_t(joint.a)].isStatic() && bodies[size_t(joint.b)].isStatic()) throw std::runtime_error("CubeJoints: сочленение двух неподвижных тел");
        records.push_back(recordOf(joint, bodies, order));
    }
    const std::vector<int> colors = colorsOf(records, dynamic);
    std::vector<size_t> byColor(records.size());
    for (size_t i = 0; i < byColor.size(); ++i) byColor[i] = i;
    std::stable_sort(byColor.begin(), byColor.end(), [&](size_t x, size_t y) { return colors[x] < colors[y]; });
    std::vector<std::uint8_t> bytes(records.size() * sizeof(JointF));
    std::vector<int> jointed;
    std::vector<long long> joined;
    for (size_t place = 0; place < byColor.size(); ++place) {
        const JointF& record = records[byColor[place]];
        std::memcpy(bytes.data() + place * sizeof(JointF), &record, sizeof(JointF));
        if (size_t(colors[byColor[place]]) == colorCount_.size()) colorStart_.push_back(int(place)), colorCount_.push_back(0);
        ++colorCount_.back();
        for (int body : {record.a, record.b})
            if (body < dynamic) jointed.push_back(body);
        joined.push_back((static_cast<long long>(std::min(record.a, record.b)) << 32) | std::max(record.a, record.b));
    }
    jointed = sortedUnique(jointed), joined = sortedUnique(joined);
    bodies_ = int(jointed.size()), pairs_ = int(joined.size());
    records_.upload(bytes), jointed_.upload(jointed, jointed.size()), joined_.upload(joined, joined.size());
}

void CubeJoints::solve(void* rigid, int phase, const float* soft) {
    for (size_t c = 0; c < colorCount_.size(); ++c) {
        int first = colorStart_[c], count = colorCount_[c];
        void* arguments[] = {rigid, records_.argument(), &first, &count, &phase, const_cast<float*>(soft)};
        device_.launch(solve_, count, arguments);
    }
}

void CubeJoints::pinIslands(void* parent, void* touched, void* pairsIn, int limit) {
    void* arguments[] = {jointed_.argument(), &bodies_, parent, touched, pairsIn, &limit};
    device_.launch(pin_, bodies_, arguments);
}

} // namespace kp::gpu
