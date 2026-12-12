// Ядра решателя и счётчики полос не изменяются. Метка охватывает штатный вызов целого блока.
#include "contact_solver.h"

extern int kpPcSetRelax(int next);
#define KP_RELAX_BLOCK(name) \
    void __real_##name(b3SolverBlock block,b3StepContext* context); \
    void __wrap_##name(b3SolverBlock block,b3StepContext* context) { \
        const int previous=kpPcSetRelax(1); \
        __real_##name(block,context); \
        kpPcSetRelax(previous); \
    }

KP_RELAX_BLOCK(b3SolveContacts_Convex)
KP_RELAX_BLOCK(b3SolveContacts_MeshWide)
void __real_b3SolveContacts_Overflow(b3StepContext*);
void __wrap_b3SolveContacts_Overflow(b3StepContext* context) {
    const int previous=kpPcSetRelax(1);
    __real_b3SolveContacts_Overflow(context);
    kpPcSetRelax(previous);
}
