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

// Фаза phase по цветам больших островов, цвет за цветом: одиночные пары цвета разом (cubeSolvePairs, у процессора — пачками,
// CubeWide), группы пар составных тел — нить на группу, её пары по очереди (cubeSolveGroups); step — постоянные подшага (StepF). У
// процессора все цвета с пачками идут одним запуском (CubeWide::solveColors) — ответ тот же, что у запуска на цвет: переполнение,
// единственный цвет без пачек, идёт последним и так и так; группы цвета там делят между собой потоки его кусков.
void CubeSystem::solve(int phase, const void* step) {
    Buffers& b = *m_buffers;
    const bool packed = m_wide && phase <= 2, together = packed;
    if (together) m_wide->solveColors(phase, step);
    for (size_t c = 0; c < m_colorCount.size(); ++c) {
        int first = m_colorStart[c], count = m_colorCount[c], firstGroup = m_groupStart[c], groups = m_groupCount[c];
        if (m_bigCount[c] == 0 || (together && m_wide->has(c))) continue;
        void* pairs[] = {&b.rigid, b.colors.colored.argument(), b.colors.coloredExtra.argument(), b.islands.inIsland.argument(), b.colors.chain.argument(),
                         &first, &count, &phase, const_cast<void*>(step)};
        void* chains[] = {&b.rigid, b.colors.colored.argument(), b.colors.coloredExtra.argument(), b.islands.inIsland.argument(), b.colors.groupSlots.argument(),
                        &firstGroup, &groups, &phase, const_cast<void*>(step)};
        void* overflow[] = {&b.rigid, b.colors.colored.argument(), b.colors.coloredExtra.argument(), b.islands.inIsland.argument(), &first, &count, &phase,
                            const_cast<void*>(step)};
        if (c == size_t(kOverflow)) m_device.launch(m_kernels->solveOverflow, 1, overflow, 1);
        else if (!(packed && m_wide->solve(c, first, count, phase, step)))
            m_device.launch(m_kernels->solvePairs, count, pairs);
        if (c != size_t(kOverflow) && m_pieces != m_count) m_device.launch(m_kernels->solveGroups, groups, chains); // у простых тел групп нет
    }
}

// Тела, летящие весь кадр (Islands::flight): без пар с точками, сочленений и внешней силы — их сдвиг за подшаг идёт по параболе
// (cubeIntegrateVelocities).
void CubeSystem::markFlight() {
    Buffers& b = *m_buffers;
    void* start[] = {m_bodies->wrenches(), &m_dynamic, b.islands.flight.argument()};
    m_device.launch(m_kernels->flightStart, m_dynamic, start);
    Address none = 0;
    int held = m_joints ? m_joints->jointedCount() : 0, grounded = m_touching + held;
    void* marks[] = {b.colors.colored.argument(), &m_touching, m_joints ? m_joints->jointed() : &none, &held, &m_dynamic, b.islands.flight.argument()};
    if (grounded > 0) m_device.launch(m_kernels->flightGrounded, grounded, marks);
}

// Подшаги мягкого шага Box3D: скорости, тёплый старт, толкание, позиции, расслабление; после них — отскок. Малые острова решаются
// своим ядром целиком (solveIslands), проходы по карте — только для больших и для сочленений (CubeJoints). Частоты контакта f (пары подвижных тел) и f₀ (с
// неподвижным телом, затухание половинное) вместе не выше f + 1,5 f₀ ≤ 1 / (2 h): за этой границей покоящиеся тела дрожат (Т22);
// лишнее снимается с обеих в одно число раз. При f₀ = 2 f это предел Box3D «f не выше восьмой доли частоты подшагов» (physics_world.c).
void CubeSystem::substeps(float dt) {
    markFlight();
    Buffers& b = *m_buffers;
    float h = dt / float(m_settings.substeps);
    const float limit = 0.125f / h, load = (m_settings.contactHertz + 1.5f * m_settings.staticHertz) / 4;
    const float hertz = load > limit ? limit * (m_settings.contactHertz / load) : m_settings.contactHertz;
    const float staticHertz = load > limit ? limit * (m_settings.staticHertz / load) : m_settings.staticHertz;
    // Цепочки групп пар — с конца на нечётном кадре: при одном порядке машинка на составных колёсах уходит вбок (robots.py, car_same).
    const StepF step{1 / h, m_settings.contactSpeed, m_settings.restitutionThreshold, m_frame % 2 == 1 ? 1.0f : 0.0f,
                     softness(hertz, m_settings.dampingRatio, h), softness(staticHertz, m_settings.dampingRatio / 2, h)};
    Float3 gravity{m_settings.gravity[0], m_settings.gravity[1], m_settings.gravity[2]};
    void* velocities[] = {&b.rigid, b.islands.islandOf.argument(), b.islands.flight.argument(), &gravity, &h, &m_settings.damping, &m_settings.maxSpeed};
    void* positions[] = {&b.rigid, b.islands.islandOf.argument(), &h};
    const struct {
        SoftnessF soft;
        float h;
    } joint{softness(std::min(m_settings.jointHertz, 0.25f / h), m_settings.jointDampingRatio, h), h}; // JointStep ядра
    // Сочленения — перед контактами: последнее слово у контактов, тела не входят друг в друга. На нечётном подшаге цвета
    // сочленений идут с конца: первое в обходе сочленение тела берёт больше нагрузки, и при одном порядке перекос копится —
    // машинку на четырёх шарнирах уводило вбок на 6 мм за метр, с чередованием — на 1 (опыт sweep_order, 100 машинок).
    bool backward = false;
    const auto pass = [&](int phase) {
        if (m_joints) m_joints->solve(&b.rigid, phase, &joint, backward);
        solve(phase, &step);
    };
    if (m_restitution && m_settings.impactSweeps > 0 && m_touching > 0) { // пары с точками лежат по цветам подряд: m_touching мест
        Float3 gravity{m_settings.gravity[0], m_settings.gravity[1], m_settings.gravity[2]};
        void* impacts[] = {&b.rigid, b.colors.colored.argument(), b.colors.coloredExtra.argument(), &m_touching, &dt, &m_settings.restitutionThreshold, &m_settings.impactSweeps, &gravity};
        m_device.launch(m_kernels->impacts, 1, impacts, 1);
    }
    if (m_islands > 0) solveIslands(&step, h);
    if (m_wide) { // у простых тел групп нет: каждая пара одна у своей пары тел
        const std::vector<int> none(m_groupCount.size(), 0);
        m_wide->prepare(m_colorStart, m_colorCount, m_groupStart, m_pieces == m_count ? none : m_groupCount, m_bigCount, kOverflow, &step);
    }
    for (int s = 0; s < m_settings.substeps; ++s) {
        backward = s % 2 == 1;
        m_bodies->push(b.islands.islandOf.argument(), h);
        m_device.launch(m_kernels->integrateVelocities, m_dynamic, velocities);
        if (m_settings.warmStart) pass(0);
        pass(1);
        m_device.launch(m_kernels->integratePositions, m_dynamic, positions);
        if (m_wide) m_wide->posesMoved();
        if (m_settings.relax) pass(2);
    }
    if (m_wide) m_wide->keep();
    for (int k = 0; m_restitution && k < m_settings.restitutionIterations; ++k) solve(3, &step);
}

} // namespace kp::gpu
