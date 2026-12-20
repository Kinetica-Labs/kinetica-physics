// Шаг 4 кадра массового режима — острова: объединение тел по парам, малые острова подряд и пачками на варп, их решение целиком.
// Ядра — kernels/CubeIslands.cu и kernels/CubeIslandSolver.cu.

#include "CubeSystemMemory.h"

#include "CubeBodies.h"
#include "CubeJoints.h"
#include "CubeSleep.h"

#include <algorithm>
#include <stdexcept>
#include <vector>

namespace kp::gpu {

// Память шага — по подвижным телам и местам пар; жёсткие острова — под rigidPairs пар (1 — без жёсткого решения: отклик и цвета
// тогда не нужны). Тела вне островов, места пар не островом: без островов всё решается проходами по карте.
CubeSystem::Buffers::Islands::Islands(const Device& d, int dynamic, int capacity, int rigidPairs)
    : parent(d, size_t(dynamic)), touched(d, size_t(dynamic)), bodiesIn(d, size_t(dynamic)), pairsIn(d, size_t(dynamic)), small(d, size_t(dynamic)),
      smallStart(d, size_t(dynamic)), islandRoot(d, size_t(dynamic)), islandTotal(d, 1), bodyCount(d, size_t(dynamic)), pairCountIsland(d, size_t(dynamic)),
      bodyStart(d, size_t(dynamic)), pairStartIsland(d, size_t(dynamic)), bodyFill(d, size_t(dynamic)), pairFill(d, size_t(dynamic)),
      islandOf(d, size_t(dynamic)), islandBodies(d, size_t(dynamic)), islandPairs(d, size_t(capacity)), inIsland(d, size_t(capacity)),
      slotColor(d, size_t(capacity)), bigCount(d, kColorSlots), batches(d, 5 * size_t(dynamic)), rigidRows(d, size_t(kRowFloats) * size_t(rigidPairs)),
      rigidDv(d, rigidPairs > 1 ? 3 * size_t(dynamic) : 3), rigidDw(d, rigidPairs > 1 ? 3 * size_t(dynamic) : 3), rigidMarks(d, 3 * size_t(rigidPairs)),
      rigidUsed(d, rigidPairs > 1 ? size_t(dynamic) : 1) {
    islandOf.upload(std::vector<int>(size_t(dynamic), -1)), inIsland.upload(std::vector<int>(size_t(capacity), 0));
}

// Новые места пар — не островом, как при создании.
void CubeSystem::Buffers::Islands::grow(size_t capacity) {
    const size_t was = inIsland.bytes() / sizeof(int);
    for (DeviceArray<int>* one : {&islandPairs, &inIsland, &slotColor}) one->grow(capacity);
    std::vector<int> zeros(capacity - was, 0);
    inIsland.upload(zeros.data(), was, zeros.size());
}

// Острова кадра (A2a): корни тел — объединением по парам с точками, тела и пары каждого корня, признак малого острова; остров
// тела с сочленением или под внешней силой — большой (CubeJoints::pinIslands, CubeBodies::pinIslands). По ним же решается, какие
// острова кадра спят (CubeSleep::decide): спящий — не малый и не большой.
void CubeSystem::uniteIslands(int active) {
    Buffers& b = *m_buffers;
    void* reset[] = {b.islands.parent.argument(), b.islands.touched.argument(), b.islands.bodiesIn.argument(), b.islands.pairsIn.argument(),
                     b.islands.islandOf.argument(), b.islands.bodyFill.argument(), b.islands.pairFill.argument(), &m_dynamic};
    m_device.launch(m_kernels->islandReset, m_dynamic, reset);
    Address awake = 0; // без сна ядрам — нулевые указатели вместо счёта покоя, признака сна и счёта пар с нагрузкой
    void* unite[] = {b.colors.colored.argument(), &active, &m_dynamic, b.islands.parent.argument(), b.islands.touched.argument(),
                     m_sleep ? m_sleep->loaded().argument() : &awake};
    m_device.launch(m_kernels->islandUnite, active, unite);
    void* bodies[] = {b.islands.parent.argument(), b.islands.touched.argument(), b.islands.bodiesIn.argument(), &m_dynamic};
    m_device.launch(m_kernels->islandBodies, m_dynamic, bodies);
    void* pairs[] = {b.colors.colored.argument(), &active, b.islands.parent.argument(), b.islands.pairsIn.argument()};
    m_device.launch(m_kernels->islandPairs, active, pairs);
    int limit = std::max(std::min(m_settings.islandPairs, kWarpPairs), m_settings.rigidPairs);
    if (m_joints)
        m_joints->pinIslands(b.islands.parent.argument(), b.islands.touched.argument(), b.islands.pairsIn.argument(), limit,
                            m_sleep ? m_sleep->rest().argument() : &awake);
    m_bodies->pinIslands(b.islands.parent.argument(), b.islands.touched.argument(), b.islands.pairsIn.argument(), limit);
    if (m_sleep)
        m_sleep->decide(&b.rigid, b.islands.parent.argument(), b.islands.touched.argument(), b.islands.islandOf.argument(), b.colors.colored.argument(), active);
    void* small[] = {b.islands.bodiesIn.argument(), b.islands.pairsIn.argument(), &m_dynamic, &limit, m_sleep ? m_sleep->asleep().argument() : &awake,
                     b.islands.small.argument()};
    m_device.launch(m_kernels->islandSmall, m_dynamic, small);
}

// Малые острова подряд: номера по корням, размеры и начала, тела и места пар по островам. Процессор читает число островов и
// пары больших островов по цветам — по ним запускаются cubeSolveIslands и проходы по карте.
void CubeSystem::listIslands(int active) {
    Buffers& b = *m_buffers;
    scan(b.islands.small.argument(), b.islands.smallStart.argument(), m_dynamic);
    void* compact[] = {b.islands.small.argument(), b.islands.smallStart.argument(), &m_dynamic, b.islands.islandRoot.argument(),
                       b.islands.islandTotal.argument()};
    m_device.launch(m_kernels->compact, m_dynamic, compact);
    void* sizes[] = {b.islands.islandRoot.argument(), b.islands.islandTotal.argument(), b.islands.bodiesIn.argument(), b.islands.pairsIn.argument(), &m_dynamic,
                     b.islands.bodyCount.argument(), b.islands.pairCountIsland.argument()};
    m_device.launch(m_kernels->islandSizes, m_dynamic, sizes);
    scan(b.islands.bodyCount.argument(), b.islands.bodyStart.argument(), m_dynamic);
    scan(b.islands.pairCountIsland.argument(), b.islands.pairStartIsland.argument(), m_dynamic);
    void* bodies[] = {b.islands.parent.argument(), b.islands.touched.argument(), b.islands.small.argument(), b.islands.smallStart.argument(),
                      b.islands.bodyStart.argument(), b.islands.bodyFill.argument(), &m_dynamic, b.islands.islandOf.argument(),
                      b.islands.islandBodies.argument()};
    m_device.launch(m_kernels->islandScatterBodies, m_dynamic, bodies);
    b.islands.bigCount.upload(std::vector<int>(kColorSlots, 0));
    void* pairs[] = {b.colors.list.argument(), &active, b.colors.pairColor[b.current].argument(), b.colors.slotOf[b.current].argument(),
                     b.colors.colored.argument(), b.islands.islandOf.argument(), &m_dynamic, b.islands.pairStartIsland.argument(), b.islands.pairFill.argument(),
                     b.islands.islandPairs.argument(), b.islands.inIsland.argument(), b.islands.slotColor.argument(), b.islands.bigCount.argument()};
    m_device.launch(m_kernels->islandScatterPairs, active, pairs);
    std::vector<int> total;
    b.islands.islandTotal.download(total), b.islands.bigCount.download(m_bigCount);
    m_islands = total[0];
    if (m_islands > 0) packIslands();
}

// Пачки островов на варп (H128): острова подряд, пока пар не больше kWarpPairs и подвижных тел не больше kWarpBodies. Тела и
// места пар островов подряд лежат подряд — пачке нужны только начала и числа: списки в одном массиве batches. Остров крупнее
// пачки (жёсткое решение, Settings::rigidPairs) — пачка сам себе: пятый список — начало его рабочей памяти, у обычной пачки −1.
void CubeSystem::packIslands() {
    Buffers& b = *m_buffers;
    std::vector<int> bodies, pairs, bodyStart, bodyCount, pairStart, pairCount, rowStart;
    b.islands.bodyCount.download(bodies, size_t(m_islands)), b.islands.pairCountIsland.download(pairs, size_t(m_islands));
    for (int j = 0, body = 0, pair = 0; j < m_islands; body += bodies[size_t(j)], pair += pairs[size_t(j)], ++j) {
        if (pairCount.empty() || pairCount.back() + pairs[size_t(j)] > kWarpPairs || bodyCount.back() + bodies[size_t(j)] > kWarpBodies)
            bodyStart.push_back(body), bodyCount.push_back(0), pairStart.push_back(pair), pairCount.push_back(0);
        bodyCount.back() += bodies[size_t(j)], pairCount.back() += pairs[size_t(j)];
    }
    m_batches = int(pairCount.size());
    int rows = 0;
    for (int j = 0; j < m_batches; ++j) {
        const bool large = pairCount[size_t(j)] > kWarpPairs || bodyCount[size_t(j)] > kWarpBodies;
        rowStart.push_back(large ? rows : -1), rows += large ? pairCount[size_t(j)] : 0;
    }
    if (rows > m_rigidMemory) // память на кадр: растёт, как места пар, с запасом
        m_rigidMemory = rows + rows / 2, b.islands.rigidRows.grow(size_t(kRowFloats) * size_t(m_rigidMemory)), b.islands.rigidMarks.grow(3 * size_t(m_rigidMemory));
    std::vector<int> packed;
    for (const std::vector<int>* list : {&bodyStart, &bodyCount, &pairStart, &pairCount, &rowStart}) packed.insert(packed.end(), list->begin(), list->end());
    b.islands.batches.upload(packed, packed.size());
}

// Малые острова — все подшаги и отскок разом, блок из одного варпа на пачку островов (cubeSolveIslands); остров крупнее пачки —
// тем же блоком в памяти карты.
void CubeSystem::solveIslands(const void* step, float h) {
    Buffers& b = *m_buffers;
    IslandStepF k{*static_cast<const StepF*>(step), {m_settings.gravity[0], m_settings.gravity[1], m_settings.gravity[2]}, h, m_settings.damping, m_settings.maxSpeed,
                  m_settings.shockPropagation ? b.constants.touching : 0,
                  m_settings.substeps, m_restitution ? m_settings.restitutionIterations : 0, m_settings.warmStart ? 1 : 0, m_settings.relax ? 1 : 0,
                  m_settings.islandColors ? 1 : 0, m_settings.rigidPairs > 0 ? kRigidTurns : 0};
    // Списки пачек лежат в batches подряд по m_batches чисел (packIslands): начала и числа тел, начала и числа пар, начала памяти.
    const auto list = [&](int k) { return b.islands.batches.address() + Address(k) * Address(m_batches) * sizeof(int); };
    struct {
        Address bodies, bodyStart, bodyCount, pairs, pairStart, pairCount, slotColor, pairOfSlot;
    } lists{b.islands.islandBodies.address(), list(0), list(1), b.islands.islandPairs.address(), list(2), list(3), b.islands.slotColor.address(),
            b.colors.pairOfSlot.address()};
    struct {
        Address rows, marks, dv, dw, used, rowStart;
    } memory{b.islands.rigidRows.address(), b.islands.rigidMarks.address(), b.islands.rigidDv.address(), b.islands.rigidDw.address(),
             b.islands.rigidUsed.address(), list(4)};
    void* args[] = {&b.rigid, b.colors.colored.argument(), b.colors.coloredExtra.argument(), &lists, &k, &memory};
    m_device.launch(m_kernels->solveIslands, m_batches * 32, args, 32);
}

} // namespace kp::gpu
