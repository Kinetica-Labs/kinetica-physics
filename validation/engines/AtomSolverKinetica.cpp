// Адаптер предназначен для ABI a378c2e. Линкер переадресует только внешний вызов makeWide из Frame.cpp.
#include "AtomSolverPacking.h"
#include "solver/ContactConstraint.h"
#include "graph/PacketOrder.h"

#ifndef KP_ATOM_MAKE_WIDE
#error "Pass the mangled makeWide symbol from this build (nm, without demangling)"
#endif
#define KP_ATOM_STRING_(x) #x
#define KP_ATOM_STRING(x) KP_ATOM_STRING_(x)

namespace kp::boxstep {
std::unique_ptr<WideSolver> atomRealWide(PairList&, size_t) asm("__real_" KP_ATOM_STRING(KP_ATOM_MAKE_WIDE));
std::unique_ptr<WideSolver> atomObservedWide(PairList&, size_t) asm("__wrap_" KP_ATOM_STRING(KP_ATOM_MAKE_WIDE));

namespace {
void visitGroup(const PairList& list, const Batch& batch, const StepArray<char>& overflow, AtomSolverCounts& counts) {
    int rows[8];
    const bool wide = batch.count == 8;
    for (int k = 0; k < batch.count; ++k) {
        const int id = batch.contact[k];
        const auto& c = list.contacts[id];
        rows[k] = c.count;
        atomSolverRequire(c.count > 0 && c.count <= 4, "unexpected Kinetica manifold size");
        for (int i = 0; i < c.count; ++i) counts.zeroWarmRows += c.load.normal[i] == 0.0f;
        if (!wide) atomSolverScalar(&counts, c.count);
        if (wide && overflow[id]) ++counts.overflowWide;
    }
    if (wide) atomSolverPacket(&counts, rows, 8);
}

AtomSolverCounts countPlan(const PairList& list, size_t bodyCount) {
    // Штатный PacketOrder соблюдает порядок каждой подвижной стороны. Последовательность цветов как в a378c2e.
    const StepMemory::Scope temporary;
    PacketOrder order(bodyCount);
    StepArray<char> overflow(list.contacts.size(), 0);
    const auto insert = [&](int id) {
        const auto& c = list.contacts[id];
        order.insert(id, c.patch.invMassA > 0 ? c.a : -1, c.patch.invMassB > 0 ? c.b : -1);
    };
    for (int id : list.colors.back()) {
        overflow[id] = 1;
        insert(id);
    }
    for (size_t i = 0; i + 1 < list.colors.size(); ++i)
        for (int id : list.colors[i]) insert(id);
    AtomSolverCounts counts{};
    counts.overflowPatches = static_cast<long long>(list.colors.back().size());
    for (const Batch& batch : order.batches) visitGroup(list, batch, overflow, counts);
    return counts;
}
} // namespace

std::unique_ptr<WideSolver> atomObservedWide(PairList& list, size_t bodyCount) {
    auto solver = atomRealWide(list, bodyCount);
    if (const char* path = ::getenv("KP_SOLVER_PACKING")) {
        const auto counts = countPlan(list, bodyCount);
        atomSolverRequire(counts.widePatches == solver->wideContacts(), "plan disagrees with executed W8 count");
        atomSolverRequire(counts.widePatches + counts.scalarPatches == static_cast<long long>(list.contacts.size()),
                          "unaccounted Kinetica contact");
        atomSolverWrite(path, &counts);
    }
    return solver;
}
} // namespace kp::boxstep
