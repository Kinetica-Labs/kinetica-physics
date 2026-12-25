#include "Check.h"

void realtimeStepTests();
void realtimeStepParallelTests();
void restingIslandsTests();
void contactSearchTests();
void coneSolverTests();
void elasticImpactTests();
void headOnTests();
void skewedPairsTests();
void geometryTests();
void hullTests();
void collisionTests();
void contactPatchTests();
void dynamicsTests();
void exactContactTests();
void patchFrictionTests();
void seamTests();
void pendulumTests();
void coneLimitTests();
void driveTests();
void jointKindsTests();
void gearTests();
void linkageTests();
void jointReactionTests();
void wheelTests();
void vehicleTests();
void propertyTests();

int main() {
    realtimeStepTests();
    restingIslandsTests();
    contactSearchTests();
    coneSolverTests();
    elasticImpactTests();
    headOnTests();
    skewedPairsTests();
    geometryTests();
    hullTests();
    collisionTests();
    contactPatchTests();
    dynamicsTests();
    exactContactTests();
    patchFrictionTests();
    seamTests();
    pendulumTests();
    coneLimitTests();
    driveTests();
    jointKindsTests();
    gearTests();
    linkageTests();
    jointReactionTests();
    wheelTests();
    vehicleTests();
    propertyTests();
    // Большая сцена увеличивает блоки StepMemory до конца процесса.
    // Оставляем её последней, чтобы check не затирал их на каждом малом шаге.
    realtimeStepParallelTests();
    std::printf("проверок %d, отказов %d\n", kp::test::checks, kp::test::failures);
    return kp::test::failures != 0;
}
