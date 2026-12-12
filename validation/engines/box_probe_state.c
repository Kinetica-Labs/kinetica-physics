/* Read the CCD result after b3World_Step in the diagnostic executable. */
#include "body.h"
#include "physics_world.h"

int kpHadTimeOfImpact(b3WorldId worldId, b3BodyId id) {
    b3World* world = b3GetWorldFromId(worldId);
    b3Body* body = b3GetBodyFullId(world, id);
    return (b3GetBodySim(world, body)->flags & b3_hadTimeOfImpact) != 0;
}
