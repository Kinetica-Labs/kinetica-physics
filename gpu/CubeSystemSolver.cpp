// Шаг 5 кадра массового режима — подшаги: скорости, проходы по парам цвет за цветом, позиции, отскок. Ядра — kernels/CubeSolver.cu,
// у процессора пачками — CubeWide.

#include "CubeSystemMemory.h"

#include "CubeBodies.h"
#include "CubeJoints.h"
#include "CubeWide.h"

#include <algorithm>

namespace kp::gpu {
namespace {

constexpr float kTwoPi = 6.28318530717958647f;

// Мягкость пружины с частотой hertz и затуханием zeta на шаге h (Box3D b3MakeSoft).
SoftnessF softness(float hertz, float zeta, float h) {
    if (hertz == 0) return {0, 1, 0};
    const float omega = kTwoPi * hertz, a1 = 2 * zeta + h * omega, a2 = h * omega * a1, a3 = 1 / (1 + a2);
    return {omega / a1, a2 * a3, a3};
}

} // namespace

// Фаза phase по цветам больших островов, цвет за цветом: пары цвета разом (cubeSolvePairs, у процессора — пачками, CubeWide), затем
// группа принимает приращения своих пар (cubeSumGroups); step — постоянные подшага (StepF). У процессора все цвета с пачками идут
// одним запуском (CubeWide::solveColors) — ответ тот же, что у запуска на цвет: переполнение, единственный цвет без пачек, идёт
// последним и так и так; суммы групп цвета делает там поток, решивший последний кусок цвета, до начала следующего цвета.
void CubeSystem::solve(int phase, const void* step) {
    Buffers& b = *buffers_;
    const bool packed = wide_ && phase <= 2, together = packed;
    if (together) wide_->solveColors(phase, step);
    for (size_t c = 0; c < colorCount_.size(); ++c) {
        int first = colorStart_[c], count = colorCount_[c], firstGroup = groupStart_[c], groups = groupCount_[c];
        if (bigCount_[c] == 0 || (together && wide_->has(c))) continue;
        void* pairs[] = {&b.rigid, b.colors.colored.argument(), b.colors.coloredExtra.argument(), b.islands.inIsland.argument(), b.colors.chain.argument(),
                         b.colors.change.argument(), &first, &count, &phase, const_cast<void*>(step)};
        void* sums[] = {&b.rigid, b.colors.colored.argument(), b.islands.inIsland.argument(), b.colors.groupSlots.argument(), b.colors.change.argument(),
                        &firstGroup, &groups, &phase};
        void* overflow[] = {&b.rigid, b.colors.colored.argument(), b.colors.coloredExtra.argument(), b.islands.inIsland.argument(), &first, &count, &phase,
                            const_cast<void*>(step)};
        if (c == size_t(kOverflow)) device_.launch(kernels_->solveOverflow, 1, overflow, 1);
        else if (!(packed && wide_->solve(c, first, count, phase, step)))
            device_.launch(kernels_->solvePairs, count, pairs);
        if (c != size_t(kOverflow) && pieces_ != count_) device_.launch(kernels_->sumGroups, groups, sums); // у простых тел групп нет
    }
}

// Подшаги мягкого шага Box3D: скорости, тёплый старт, толкание, позиции, расслабление; после них — отскок. Малые острова решаются
// своим ядром целиком (solveIslands), проходы по карте — только для больших и для сочленений (CubeJoints). Частоты контакта f (пары подвижных тел) и f₀ (с
// неподвижным телом, затухание половинное) вместе не выше f + 1,5 f₀ ≤ 1 / (2 h): за этой границей покоящиеся тела дрожат (Т22);
// лишнее снимается с обеих в одно число раз. При f₀ = 2 f это предел Box3D «f не выше восьмой доли частоты подшагов» (physics_world.c).
void CubeSystem::substeps(float dt) {
    Buffers& b = *buffers_;
    float h = dt / float(settings_.substeps);
    const float limit = 0.125f / h, load = (settings_.contactHertz + 1.5f * settings_.staticHertz) / 4;
    const float hertz = load > limit ? limit * (settings_.contactHertz / load) : settings_.contactHertz;
    const float staticHertz = load > limit ? limit * (settings_.staticHertz / load) : settings_.staticHertz;
    const StepF step{1 / h, settings_.contactSpeed, settings_.restitutionThreshold, softness(hertz, settings_.dampingRatio, h),
                     softness(staticHertz, settings_.dampingRatio / 2, h)};
    Float3 gravity{settings_.gravity[0], settings_.gravity[1], settings_.gravity[2]};
    void* velocities[] = {&b.rigid, b.islands.islandOf.argument(), &gravity, &h, &settings_.damping, &settings_.maxSpeed};
    void* positions[] = {&b.rigid, b.islands.islandOf.argument(), &h};
    const struct {
        SoftnessF soft;
        float h;
    } joint{softness(std::min(settings_.jointHertz, 0.25f / h), settings_.jointDampingRatio, h), h}; // JointStep ядра
    // Сочленения — перед контактами: последнее слово у контактов, тела не входят друг в друга. На нечётном подшаге цвета
    // сочленений идут с конца: первое в обходе сочленение тела берёт больше нагрузки, и при одном порядке перекос копится —
    // машинку на четырёх шарнирах уводило вбок на 6 мм за метр, с чередованием — на 1 (опыт sweep_order, 100 машинок).
    bool backward = false;
    const auto pass = [&](int phase) {
        if (joints_) joints_->solve(&b.rigid, phase, &joint, backward);
        solve(phase, &step);
    };
    if (islands_ > 0) solveIslands(&step, h);
    if (wide_) { // у простых тел групп нет: каждая пара одна у своей пары тел
        const std::vector<int> none(groupCount_.size(), 0);
        wide_->prepare(colorStart_, colorCount_, groupStart_, pieces_ == count_ ? none : groupCount_, bigCount_, kOverflow, &step);
    }
    for (int s = 0; s < settings_.substeps; ++s) {
        backward = s % 2 == 1;
        bodies_->push(h);
        device_.launch(kernels_->integrateVelocities, dynamic_, velocities);
        if (settings_.warmStart) pass(0);
        pass(1);
        device_.launch(kernels_->integratePositions, dynamic_, positions);
        if (wide_) wide_->posesMoved();
        if (settings_.relax) pass(2);
    }
    if (wide_) wide_->keep();
    for (int k = 0; restitution_ && k < settings_.restitutionIterations; ++k) solve(3, &step);
}

} // namespace kp::gpu
