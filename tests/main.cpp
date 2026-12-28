#include "Check.hpp"

void realtimeStepTests();
void realtimeStepParallelTests();
void restingIslandsTests();
void contactSearchTests();
void coneSolverTests();
void elasticImpactTests();
void headOnTests();
void geometryTests();
void hullTests();
void collisionTests();
void contactPatchTests();
void motionTests();
void contactMotionTests();
void forceTests();
void compoundBodyTests();
void jointTests();
void pathJointTests();
void jointForceTests();
void filterAndRayTests();
void removalTests();
void touchEventTests();
void threadsAndMemoryTests();
void exactContactTests();
void patchFrictionTests();
void seamTests();
void pendulumTests();
void coneLimitTests();
void driveTests();
void jointKindsTests();
void gearTests();
void linkageTests();
void elasticWeldTests();
void jointReactionTests();
void vehicleTests();
void propertyTests();
void symmetryTests();
void userMathTests();

int main() {
    realtimeStepTests();
    restingIslandsTests();
    contactSearchTests();
    coneSolverTests();
    elasticImpactTests();
    headOnTests();
    geometryTests();
    hullTests();
    collisionTests();
    contactPatchTests();
    userMathTests();
    motionTests();
    contactMotionTests();
    forceTests();
    compoundBodyTests();
    jointTests();
    pathJointTests();
    jointForceTests();
    filterAndRayTests();
    removalTests();
    touchEventTests();
    threadsAndMemoryTests();
    exactContactTests();
    patchFrictionTests();
    seamTests();
    pendulumTests();
    coneLimitTests();
    driveTests();
    jointKindsTests();
    gearTests();
    linkageTests();
    elasticWeldTests();
    jointReactionTests();
    vehicleTests();
    propertyTests();
    symmetryTests();
    // Большая сцена увеличивает блоки StepMemory до конца процесса.
    // Оставляем её последней, чтобы check не затирал их на каждом малом шаге.
    realtimeStepParallelTests();
    std::printf("проверок %d, отказов %d, известных пределов %d\n", kp::test::checks, kp::test::failures,
                kp::test::knownFailures);
    return kp::test::failures != 0;
}
