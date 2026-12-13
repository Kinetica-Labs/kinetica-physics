// Шаг 2 кадра массового режима — площадки пар и записи пар решателя. Ядра — kernels/CubeManifolds.cu.

#include "CubeSystemMemory.h"

#include <vector>

namespace kp::gpu {

// Память шага — по местам пар: записи пар решателя, площадки двух кадров, признаки «есть точки» и прошлые цвета.
CubeSystem::Buffers::Contacts::Contacts(const Device& d, int capacity, int pairBytes, int patchBytes, int extraBytes)
    : found(d, size_t(capacity) * size_t(pairBytes)), foundExtra(d, size_t(capacity) * size_t(extraBytes)),
      patches{{d, size_t(capacity) * size_t(patchBytes)}, {d, size_t(capacity) * size_t(patchBytes)}}, active(d, size_t(capacity)),
      activeStart(d, size_t(capacity)), inherited(d, size_t(capacity)), reused(d, kReusedInts), deepest(d, 2), pairSize(size_t(pairBytes)),
      patchSize(size_t(patchBytes)), extraSize(size_t(extraBytes)) {
    reused.upload(std::vector<int>(kReusedInts, 0)), deepest.upload({0u, 0u});
}

void CubeSystem::Buffers::Contacts::grow(size_t capacity) {
    found.grow(capacity * pairSize), foundExtra.grow(capacity * extraSize);
    for (DeviceArray<std::uint8_t>& frame : patches) frame.grow(capacity * patchSize);
    for (DeviceArray<int>* one : {&active, &activeStart, &inherited}) one->grow(capacity);
}

// Площадки пар (cubeManifolds). Ядру — адреса прошлого кадра (PreviousFrame) и выходов этого (PairOutput), как в CubeManifolds.cu.
void CubeSystem::findPatches(float dt, int previous) {
    Buffers& b = *m_buffers;
    struct {
        Address patches, solved, solvedExtra, slotOf, first, count, color;
    } before{b.contacts.patches[previous].address(), b.colors.colored.address(), b.colors.coloredExtra.address(), b.colors.slotOf[previous].address(),
             b.broad.firstPair[previous].address(), b.broad.pairCount[previous].address(), b.colors.pairColor[previous].address()};
    struct {
        Address found, foundExtra, patches, active, slotOf, inherited, deepest;
    } out{b.contacts.found.address(), b.contacts.foundExtra.address(), b.contacts.patches[b.current].address(), b.contacts.active.address(),
          b.colors.slotOf[b.current].address(), b.contacts.inherited.address(), b.contacts.deepest.address()};
    void* args[] = {&b.rigid, &b.hullArrays, &b.constants, b.broad.pairs.argument(), b.broad.pairStart.argument(), b.broad.pairsOf.argument(), &m_capacity, &dt,
                    &before, &out, b.contacts.reused.argument()};
    m_device.launch(m_kernels->manifolds, m_capacity, args);
}

} // namespace kp::gpu
