#include "CubeJoints.h"

#include "kernels/Cubes.h"

#include <joints/BallAndSocketJoint.h>
#include <joints/FixedJoint.h>
#include <joints/HingeJoint.h>
#include <joints/SliderJoint.h>

#include <algorithm>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace kp::gpu {
namespace {

// Зеркало SolverJoint модуля float (kernels/JointKernels.cu); раскладку сверяет cubeJointLayout.
struct JointF {
    int a, b;
    JointKind kind;
    float anchorA[3], anchorB[3], axisA[3], axisB[3], rest[4], linearImpulse[3], angularImpulse[3], freedomImpulse[3];
};

void store(float* to, Vector3 v) { to[0] = float(v.x), to[1] = float(v.y), to[2] = float(v.z); }

// Составляющая единичного вектора или кватерниона во float. Мельче шага float у единицы (2⁻²⁴) она — ошибка округления рамки
// в double, а не направление: ось z из рамки выходит как (2,2e-16; 0; 1). Во float такой мусор — обычное число: плоская сцена
// уходит с ним из плоскости на 1e-16, произведения этих величин становятся денормализованными числами, а их процессор считает
// в десятки раз дольше.
float unit(Real x) { return x < Real(0x1p-24) && x > Real(-0x1p-24) ? 0 : float(x); }
void storeUnit(float* to, Vector3 v) { to[0] = unit(v.x), to[1] = unit(v.y), to[2] = unit(v.z); }

// Вид сочленения для ядра. Отказ со словами вместо угаданного ответа — на всё, чего ядро не считает.
JointKind kindOf(const Joint& joint) {
    const SingleFreedomJoint* freedom = joint.singleFreedom();
    if (freedom && (freedom->driveForce != 0 || freedom->friction != 0 || freedom->damping != 0 || freedom->stiffness != 0))
        throw std::runtime_error("CubeJoints: постоянную силу привода, трение, демпфер и пружину сочленения массовый режим пока не считает");
    if (dynamic_cast<const HingeJoint*>(&joint)) return JointKind::Hinge;
    if (dynamic_cast<const SliderJoint*>(&joint)) return JointKind::Slider;
    if (dynamic_cast<const BallAndSocketJoint*>(&joint)) return JointKind::Ball;
    if (dynamic_cast<const FixedJoint*>(&joint)) return JointKind::Weld;
    throw std::runtime_error("CubeJoints: такое сочленение массовый режим пока не считает — только шаровое, шарнир, ползун и жёсткое");
}

// Запись сочленения из его рамок (joints/Joint.h; у тела сцены они — в осях от центра масс): главная ось x каждой рамки и
// поворот тела B в осях тела A, при котором рамки совпадают, — frameA frameB⁻¹.
JointF recordOf(const Joint& joint, const std::vector<Body>& bodies, const std::vector<int>& order) {
    if (bodies[size_t(joint.a)].isStatic() && bodies[size_t(joint.b)].isStatic()) throw std::runtime_error("CubeJoints: сочленение двух неподвижных тел");
    JointF record{order[size_t(joint.a)], order[size_t(joint.b)], kindOf(joint), {}, {}, {}, {}, {}, {}, {}, {}};
    const Quaternion rest = joint.frameA * joint.frameB.conjugate();
    store(record.anchorA, joint.anchorA), storeUnit(record.axisA, joint.frameA.rotate({1, 0, 0}));
    store(record.anchorB, joint.anchorB), storeUnit(record.axisB, joint.frameB.rotate({1, 0, 0}));
    record.rest[0] = unit(rest.w), storeUnit(record.rest + 1, Vector3{rest.x, rest.y, rest.z});
    return record;
}

// Привод и пределы свободы шарнира или ползуна; у прочих сочленений — пусто. Предел шарнира — не дальше ±kHingeReach, как у
// процессора (SingleFreedomJoint::limitGap): угол отсчитывается от −π до π.
CubeJoints::Drive driveOf(const Joint& joint) {
    const SingleFreedomJoint* freedom = joint.singleFreedom();
    if (!freedom) return {};
    const Real reach = freedom->angular() && freedom->limited() ? kHingeReach : std::numeric_limits<Real>::infinity();
    return {float(freedom->driveSpeed), float(freedom->driveStrength), float(std::max(freedom->lower, -reach)), float(std::min(freedom->upper, reach)),
            freedom->holdSpeed, freedom->limited()};
}

// Раскладка записей сочленения и привода у модуля ядер — та же, что у их зеркал здесь.
void checkLayout(const Device& device) {
    DeviceArray<int> sizes(device, 2);
    void* layout[] = {sizes.argument()};
    device.launch(device.function("cubeJointLayout"), 1, layout), device.synchronize();
    std::vector<int> got;
    sizes.download(got);
    if (got[0] != int(sizeof(JointF)) || got[1] != int(sizeof(CubeJoints::Drive))) throw std::runtime_error("CubeJoints: раскладка сочленения у модуля float не та");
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

CubeJoints::CubeJoints(const Device& device, const JointSet& joints, const std::vector<Body>& bodies, const std::vector<int>& order, int dynamic)
    : device_(device), solve_(device.function("cubeSolveJoints")), solveDriven_(device.function("cubeSolveDrivenJoints")), pin_(device.function("cubeIslandPin")),
      records_(device, joints.size() * sizeof(JointF)), jointed_(device, 2 * joints.size()), joined_(device, joints.size()), place_(joints.size(), -1) {
    checkLayout(device);
    std::vector<JointF> records;
    for (const Joint& joint : joints) records.push_back(recordOf(joint, bodies, order));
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
        drives_.push_back(driveOf(joints[byColor[place]])), stale_ |= drives_.back().hold || drives_.back().limited;
        if (joints[byColor[place]].singleFreedom()) place_[byColor[place]] = int(place);
        sliders_ |= record.kind == JointKind::Slider;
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

void CubeJoints::setDrive(int joint, bool holdSpeed, float driveSpeed, float driveStrength) {
    if (place_[size_t(joint)] < 0) throw std::runtime_error("CubeJoints: привод есть только у шарнира и ползуна");
    Drive& drive = drives_[size_t(place_[size_t(joint)])];
    drive.hold = holdSpeed, drive.speed = driveSpeed, drive.strength = driveStrength, stale_ = true;
}

void CubeJoints::solve(void* rigid, int phase, const void* step, bool backward) {
    if (stale_) {
        if (!onDevice_) onDevice_ = std::make_unique<DeviceArray<Drive>>(device_, drives_.size());
        onDevice_->upload(drives_), driveAddress_ = onDevice_->address(), stale_ = false;
    }
    for (size_t turn = 0; turn < colorCount_.size(); ++turn) {
        const size_t c = backward ? colorCount_.size() - 1 - turn : turn;
        int first = colorStart_[c], count = colorCount_[c];
        void* plain[] = {rigid, records_.argument(), &first, &count, &phase, const_cast<void*>(step)};
        void* driven[] = {rigid, records_.argument(), &driveAddress_, &first, &count, &phase, const_cast<void*>(step)};
        if (sliders_ || driveAddress_ != 0) device_.launch(solveDriven_, count, driven); // полное ядро — только сцене с ползунами или приводами
        else device_.launch(solve_, count, plain);
    }
}

void CubeJoints::pinIslands(void* parent, void* touched, void* pairsIn, int limit, void* rest) {
    void* arguments[] = {jointed_.argument(), &bodies_, parent, touched, pairsIn, &limit, rest};
    device_.launch(pin_, bodies_, arguments);
}

} // namespace kp::gpu
