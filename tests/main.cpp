#include "Check.h"

void boxStepTests();
void boxStepParallelTests();
void geometryTests();
void hullTests();
void collisionTests();
void contactPatchTests();
void dynamicsTests();
void springTests();
void frictionTests();
void gearTests();
void linkageTests();
void wheelTests();
void vehicleTests();
void propertyTests();

int main() {
    boxStepTests();
    geometryTests();
    hullTests();
    collisionTests();
    contactPatchTests();
    dynamicsTests();
    springTests();
    frictionTests();
    gearTests();
    linkageTests();
    wheelTests();
    vehicleTests();
    propertyTests();
    // Большая сцена увеличивает блоки StepMemory до конца процесса.
    // Оставляем её последней, чтобы check не затирал их на каждом малом шаге.
    boxStepParallelTests();
    std::printf("проверок %d, отказов %d\n", kp::test::checks, kp::test::failures);
    return kp::test::failures != 0;
}
