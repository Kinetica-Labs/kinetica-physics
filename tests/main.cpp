#include "Check.h"

void boxStepTests();
void boxStepParallelTests();
void boxSleepTests();
void boxSearchTests();
void coneSolverTests();
void geometryTests();
void hullTests();
void collisionTests();
void contactPatchTests();
void dynamicsTests();
void exactContactTests();
void springTests();
void frictionTests();
void gearTests();
void linkageTests();
void jointReactionTests();
void wheelTests();
void vehicleTests();
void propertyTests();

int main() {
    boxStepTests();
    boxSleepTests();
    boxSearchTests();
    coneSolverTests();
    geometryTests();
    hullTests();
    collisionTests();
    contactPatchTests();
    dynamicsTests();
    exactContactTests();
    springTests();
    frictionTests();
    gearTests();
    linkageTests();
    jointReactionTests();
    wheelTests();
    vehicleTests();
    propertyTests();
    // Большая сцена увеличивает блоки StepMemory до конца процесса.
    // Оставляем её последней, чтобы check не затирал их на каждом малом шаге.
    boxStepParallelTests();
    std::printf("проверок %d, отказов %d\n", kp::test::checks, kp::test::failures);
    return kp::test::failures != 0;
}
