/* Compile as C17 with the pinned Box3D library's internal include paths and build definitions.
   Link solely into the diagnostic executable with -Wl,--wrap=b3PrepareContacts_Overflow. */
#include "physics_world.h"
#include "AtomSolverPacking.h"

void __real_b3PrepareContacts_Overflow(b3StepContext* context);
void __wrap_b3PrepareContacts_Overflow(b3StepContext* context);

static int atomBoxRows(const b3World* world, const b3Manifold* m, AtomSolverCounts* counts) {
    atomSolverRequire(m->pointCount >= 0 && m->pointCount <= 4, "unexpected manifold size");
    for (int i = 0; i < m->pointCount; ++i)
        counts->zeroWarmRows += !world->enableWarmStarting || m->points[i].normalImpulse == 0.0f;
    return m->pointCount;
}

static void atomBoxPackets(const b3World* world, const b3GraphColor* color, AtomSolverCounts* counts) {
    atomSolverRequire(color->contacts.count == 0 && color->jointSims.count == 0, "requires convex contacts without joints");
    int n = color->convexContacts.count;
    if (n) atomSolverRequire(color->wideConstraintCount == (n + 7) / 8, "native setup disagrees with W8 count");
    for (int start = 0; start < n; start += 8) {
        int rows[8], live = n - start < 8 ? n - start : 8;
        for (int lane = 0; lane < live; ++lane) {
            int id = color->convexContacts.data[start + lane];
            const b3Contact* contact = b3Array_Get(world->contacts, id);
            atomSolverRequire(contact->manifoldCount == 1, "multi-manifold W8");
            rows[lane] = atomBoxRows(world, contact->manifolds, counts);
        }
        atomSolverPacket(counts, rows, live);
    }
}

static void atomBoxOverflow(const b3World* world, const b3GraphColor* color, AtomSolverCounts* counts) {
    atomSolverRequire(color->convexContacts.count == 0 && color->jointSims.count == 0, "unexpected overflow type");
    for (int i = 0; i < color->contacts.count; ++i) {
        int id = color->contacts.data[i].contactId;
        const b3Contact* contact = b3Array_Get(world->contacts, id);
        atomSolverRequire(contact->manifoldCount == 1, "requires convex overflow");
        atomSolverScalar(counts, atomBoxRows(world, contact->manifolds, counts));
        ++counts->overflowPatches;
    }
}

void __wrap_b3PrepareContacts_Overflow(b3StepContext* context) {
    __real_b3PrepareContacts_Overflow(context);
    const char* path = getenv("KP_SOLVER_PACKING");
    if (!path) return;
    const b3World* world = context->world;
    atomSolverRequire(world->simdWidth == 8 && context->subStepCount == 32, "requires native W8/32");
    AtomSolverCounts counts = {0};
    for (int color = 0; color < B3_OVERFLOW_INDEX; ++color)
        atomBoxPackets(world, context->graph->colors + color, &counts);
    atomBoxOverflow(world, context->graph->colors + B3_OVERFLOW_INDEX, &counts);
    atomSolverWrite(path, &counts);
}
